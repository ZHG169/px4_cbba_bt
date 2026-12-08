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

Vec3 NoFlyRouter::clamp(const Vec3 & goal, std::string * zone) const
{
  Vec3 p = goal;
  // 推出一區可能落進相鄰的另一區：最多推幾次
  for (int iter = 0; iter < 4; ++iter) {
    const NoFlyBox * hit = nullptr;
    for (const NoFlyBox & b : zones_) {
      if (inside(inflate(b, 0.5 * clearance_), p.x, p.y)) {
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
  // 擋路的區域：外加 h；自己在裡面的那一區不擋（要能飛出去）
  std::vector<NoFlyBox> walls;
  for (const NoFlyBox & b : zones_) {
    const NoFlyBox w = inflate(b, h);
    if (!inside(w, from.x, from.y)) {
      walls.push_back(w);
    }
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
  for (const NoFlyBox & w : walls) {
    const NoFlyBox c = inflate(w, clearance_ - h);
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
