#include "uav_px4_bt/nofly.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace uav_px4_bt
{

namespace
{

NoFlyBox inflate(const NoFlyBox & b, double m)
{
  return {b.id, b.x0 - m, b.x1 + m, b.y0 - m, b.y1 + m};
}

bool inside(const NoFlyBox & b, double x, double y)
{
  return x > b.x0 && x < b.x1 && y > b.y0 && y < b.y1;
}

// 線段 (ax, ay)→(bx, by) 有沒有穿過矩形內部（slab 法；只碰到邊不算）
bool crosses(const NoFlyBox & b, double ax, double ay, double bx, double by)
{
  double t0 = 0.0, t1 = 1.0;
  const double d[2] = {bx - ax, by - ay};
  const double lo[2] = {b.x0 - ax, b.y0 - ay};
  const double hi[2] = {b.x1 - ax, b.y1 - ay};
  for (int k = 0; k < 2; ++k) {
    if (std::fabs(d[k]) < 1e-12) {
      if (lo[k] >= 0.0 || hi[k] <= 0.0) {   // 平行、在外面（或剛好在邊上）
        return false;
      }
      continue;
    }
    double ta = lo[k] / d[k], tb = hi[k] / d[k];
    if (ta > tb) {
      std::swap(ta, tb);
    }
    t0 = std::max(t0, ta);
    t1 = std::min(t1, tb);
    if (t1 - t0 <= 1e-9) {
      return false;
    }
  }
  return true;
}

}  // namespace

void NoFlyRouter::setZones(std::vector<NoFlyBox> zones, double clearance)
{
  for (NoFlyBox & b : zones) {
    if (b.x0 > b.x1) {
      std::swap(b.x0, b.x1);
    }
    if (b.y0 > b.y1) {
      std::swap(b.y0, b.y1);
    }
  }
  zones_ = std::move(zones);
  clearance_ = std::max(clearance, 0.2);
}

std::string NoFlyRouter::zoneAt(double x, double y) const
{
  for (const NoFlyBox & b : zones_) {
    if (inside(b, x, y)) {
      return b.id;
    }
  }
  return {};
}

Vec3 NoFlyRouter::limitVelocity(const Vec3 & pos, const Vec3 & vel, double horizon, double margin,
  std::string * zone) const
{
  Vec3 v = vel;
  for (const NoFlyBox & b : zones_) {
    if (inside(b, pos.x, pos.y)) {
      continue;
    }
    const NoFlyBox m = inflate(b, margin);
    const double ax = pos.x + v.x * horizon, ay = pos.y + v.y * horizon;
    if (!inside(m, ax, ay) && !crosses(m, pos.x, pos.y, ax, ay)) {
      continue;
    }
    // 從外面看，自己在哪一面外（x 方向還是 y 方向離得遠就是那一面）；拿掉朝那一面的分量
    const double dx = std::max(b.x0 - pos.x, pos.x - b.x1);
    const double dy = std::max(b.y0 - pos.y, pos.y - b.y1);
    if (dx >= dy) {
      if (pos.x < b.x0 && v.x > 0.0) {
        v.x = 0.0;
      } else if (pos.x > b.x1 && v.x < 0.0) {
        v.x = 0.0;
      }
    } else {
      if (pos.y < b.y0 && v.y > 0.0) {
        v.y = 0.0;
      } else if (pos.y > b.y1 && v.y < 0.0) {
        v.y = 0.0;
      }
    }
    if (zone != nullptr) {
      *zone = b.id;
    }
  }
  return v;
}

Vec3 NoFlyRouter::clamp(const Vec3 & goal, std::string * zone) const
{
  Vec3 p = goal;
  // 推出一區可能落進相鄰的另一區：最多推幾次
  for (int iter = 0; iter < 4; ++iter) {
    const NoFlyBox * hit = nullptr;
    for (const NoFlyBox & b : zones_) {
      // 離邊線不到 clearance 的目標也移出去（2026-12-09：observer 的站點在邊線外 0.5 m，停下時衝過頭 0.1 m 進到禁飛區）
      if (inside(inflate(b, clearance_ - 0.05), p.x, p.y)) {
        hit = &b;
        break;
      }
    }
    if (hit == nullptr) {
      return p;
    }
    if (zone != nullptr && zone->empty()) {
      *zone = hit->id;
    }
    const NoFlyBox c = inflate(*hit, clearance_);
    // 最近的一邊
    const double dl = p.x - c.x0, dr = c.x1 - p.x, db = p.y - c.y0, dt = c.y1 - p.y;
    const double m = std::min({dl, dr, db, dt});
    if (m == dl) {
      p.x = c.x0;
    } else if (m == dr) {
      p.x = c.x1;
    } else if (m == db) {
      p.y = c.y0;
    } else {
      p.y = c.y1;
    }
  }
  return p;
}

NoFlyRoute NoFlyRouter::route(const Vec3 & from, const Vec3 & goal) const
{
  NoFlyRoute out;
  out.next = goal;
  if (zones_.empty()) {
    return out;
  }
  const double h = 0.5 * clearance_;
  // 擋路的區域：外加 h。真的在禁飛區裡的那一區不擋（要能飛出去）；在外加的那一圈裡（禁飛區外、但不到 h）時照樣擋，
  // 只是外加縮到自己的位置以內（2026-12-09：停在邊線外 0.5 m 的無人機被當成「在裡面」，那一區不擋，直接穿過整個禁飛區）
  std::vector<NoFlyBox> walls, raws;   // 擋路的範圍、禁飛區本身（角落從本身外加 clearance）
  for (const NoFlyBox & b : zones_) {
    if (inside(b, from.x, from.y)) {
      continue;
    }
    const double dx = std::max({b.x0 - from.x, from.x - b.x1, 0.0});
    const double dy = std::max({b.y0 - from.y, from.y - b.y1, 0.0});
    const double gap = std::max(dx, dy);      // 離禁飛區多遠（外面，軸對齊的距離）
    walls.push_back(inflate(b, std::min(h, std::max(0.0, gap - 0.05))));
    raws.push_back(b);
  }
  const auto clear = [&walls](double ax, double ay, double bx, double by, std::string * id) {
      for (const NoFlyBox & w : walls) {
        if (crosses(w, ax, ay, bx, by)) {
          if (id != nullptr) {
            *id = w.id;
          }
          return false;
        }
      }
      return true;
    };
  std::string first;
  if (clear(from.x, from.y, goal.x, goal.y, &first)) {
    return out;
  }
  out.zone = first;
  // 可視圖：起點、終點、每個擋路區域外加 clearance 的四個角（落在別的區域裡的不用）
  struct Node { double x, y; };
  std::vector<Node> nodes{{from.x, from.y}, {goal.x, goal.y}};
  for (const NoFlyBox & raw : raws) {
    const NoFlyBox c = inflate(raw, clearance_);
    for (const Node & k : {Node{c.x0, c.y0}, Node{c.x1, c.y0}, Node{c.x1, c.y1}, Node{c.x0, c.y1}}) {
      bool ok = true;
      for (const NoFlyBox & o : walls) {
        ok = ok && !inside(o, k.x, k.y);
      }
      if (ok) {
        nodes.push_back(k);
      }
    }
  }
  const std::size_t n = nodes.size();
  std::vector<double> dist(n, std::numeric_limits<double>::infinity());
  std::vector<std::size_t> prev(n, n);
  std::vector<bool> done(n, false);
  dist[0] = 0.0;
  for (std::size_t iter = 0; iter < n; ++iter) {
    std::size_t u = n;
    for (std::size_t i = 0; i < n; ++i) {
      if (!done[i] && (u == n || dist[i] < dist[u])) {
        u = i;
      }
    }
    if (u == n || !std::isfinite(dist[u]) || u == 1) {
      break;
    }
    done[u] = true;
    for (std::size_t v = 0; v < n; ++v) {
      if (done[v] || !clear(nodes[u].x, nodes[u].y, nodes[v].x, nodes[v].y, nullptr)) {
        continue;
      }
      const double d = dist[u] + std::hypot(nodes[v].x - nodes[u].x, nodes[v].y - nodes[u].y);
      if (d < dist[v]) {
        dist[v] = d;
        prev[v] = u;
      }
    }
  }
  if (!std::isfinite(dist[1])) {
    out.blocked = true;   // 被包住（不該發生）：照直線飛
    return out;
  }
  std::size_t k = 1;
  while (prev[k] != 0 && prev[k] != n) {
    k = prev[k];
  }
  out.next = {nodes[k].x, nodes[k].y, goal.z};
  out.detour = k != 1;
  return out;
}

}  // namespace uav_px4_bt
