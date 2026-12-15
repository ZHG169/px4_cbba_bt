#include "uav_px4_bt/grid_router.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace uav_px4_bt
{

void GridRouter::setMap(int width, int height, double resolution, double origin_x, double origin_y,
  const std::vector<std::uint8_t> & occupied, double clearance)
{
  width_ = width;
  height_ = height;
  res_ = resolution;
  ox_ = origin_x;
  oy_ = origin_y;
  clearance_ = clearance;
  walls_ = occupied;
  walls_.resize(static_cast<std::size_t>(width) * height, 0);
  inflate();
}

void GridRouter::blockBox(double x0, double y0, double x1, double y1)
{
  if (empty()) {
    return;
  }
  const Cell a = cellOf(std::min(x0, x1), std::max(y0, y1));
  const Cell b = cellOf(std::max(x0, x1), std::min(y0, y1));
  for (int r = std::max(0, a.r); r <= std::min(height_ - 1, b.r); ++r) {
    for (int c = std::max(0, a.c); c <= std::min(width_ - 1, b.c); ++c) {
      walls_[static_cast<std::size_t>(r) * width_ + c] = 1;
    }
  }
  inflate();
}

void GridRouter::inflate()
{
  // 每一格到最近的牆的距離（兩遍的 chamfer 距離，3-4 權重的近似）≤ clearance → 不能飛
  const std::size_t n = static_cast<std::size_t>(width_) * height_;
  constexpr int kBig = std::numeric_limits<int>::max() / 4;
  std::vector<int> d(n, kBig);
  for (std::size_t i = 0; i < n; ++i) {
    if (walls_[i]) {
      d[i] = 0;
    }
  }
  const auto at = [&](int c, int r) -> int & {return d[static_cast<std::size_t>(r) * width_ + c];};
  for (int r = 0; r < height_; ++r) {
    for (int c = 0; c < width_; ++c) {
      int & v = at(c, r);
      if (c > 0) {v = std::min(v, at(c - 1, r) + 3);}
      if (r > 0) {v = std::min(v, at(c, r - 1) + 3);}
      if (c > 0 && r > 0) {v = std::min(v, at(c - 1, r - 1) + 4);}
      if (c + 1 < width_ && r > 0) {v = std::min(v, at(c + 1, r - 1) + 4);}
    }
  }
  for (int r = height_ - 1; r >= 0; --r) {
    for (int c = width_ - 1; c >= 0; --c) {
      int & v = at(c, r);
      if (c + 1 < width_) {v = std::min(v, at(c + 1, r) + 3);}
      if (r + 1 < height_) {v = std::min(v, at(c, r + 1) + 3);}
      if (c + 1 < width_ && r + 1 < height_) {v = std::min(v, at(c + 1, r + 1) + 4);}
      if (c > 0 && r + 1 < height_) {v = std::min(v, at(c - 1, r + 1) + 4);}
    }
  }
  const double limit = clearance_ / res_ * 3.0;   // 距離單位是 1/3 格
  blocked_.assign(n, 0);
  for (std::size_t i = 0; i < n; ++i) {
    blocked_[i] = d[i] <= limit ? 1 : 0;
  }
  path_.clear();
  has_goal_ = false;
}

GridRouter::Cell GridRouter::cellOf(double x, double y) const
{
  return {static_cast<int>(std::floor((x - ox_) / res_)), height_ - 1 - static_cast<int>(std::floor((y - oy_) / res_))};
}

Vec3 GridRouter::center(const Cell & k, double z) const
{
  return {ox_ + (k.c + 0.5) * res_, oy_ + (height_ - 1 - k.r + 0.5) * res_, z};
}

bool GridRouter::free(double x, double y) const
{
  if (empty()) {
    return true;
  }
  const Cell k = cellOf(x, y);
  return freeCell(k.c, k.r);
}

bool GridRouter::lineFree(double x0, double y0, double x1, double y1) const
{
  if (empty()) {
    return true;
  }
  // 以半格為步長走過去（比 Bresenham 保守：斜線擦過角落也算擋）
  const double len = std::hypot(x1 - x0, y1 - y0);
  const int steps = std::max(1, static_cast<int>(std::ceil(len / (res_ * 0.5))));
  for (int i = 0; i <= steps; ++i) {
    const double t = static_cast<double>(i) / steps;
    if (!free(x0 + t * (x1 - x0), y0 + t * (y1 - y0))) {
      return false;
    }
  }
  return true;
}

bool GridRouter::nearestFree(const Cell & from, Cell & out) const
{
  // 一圈一圈往外（方形的環），取歐氏距離最近的能飛的格子；環的半徑超過目前最好的距離就停。搜尋範圍 10 m。
  // （2026-12-13：原本用 BFS 步數，斜走和直走一樣算，挑到的點偏了 0.65 m）
  const int reach = static_cast<int>(10.0 / res_);
  double best = std::numeric_limits<double>::infinity();
  bool found = false;
  for (int k = 0; k <= reach; ++k) {
    if (found && k > best) {
      break;
    }
    for (int dr = -k; dr <= k; ++dr) {
      for (int dc = -k; dc <= k; ++dc) {
        if (std::max(std::abs(dr), std::abs(dc)) != k) {
          continue;   // 只看這一圈
        }
        const Cell n{from.c + dc, from.r + dr};
        if (!freeCell(n.c, n.r)) {
          continue;
        }
        const double d = std::hypot(dr, dc);
        if (d < best) {
          best = d;
          out = n;
          found = true;
        }
      }
    }
  }
  return found;
}

Vec3 GridRouter::clamp(const Vec3 & goal, bool * moved) const
{
  if (moved != nullptr) {
    *moved = false;
  }
  if (empty() || free(goal.x, goal.y)) {
    return goal;
  }
  Cell k;
  if (!nearestFree(cellOf(goal.x, goal.y), k)) {
    return goal;
  }
  if (moved != nullptr) {
    *moved = true;
  }
  return center(k, goal.z);
}

bool GridRouter::plan(const Cell & start, const Cell & goal)
{
  path_.clear();
  const std::size_t n = static_cast<std::size_t>(width_) * height_;
  const auto idx = [&](const Cell & k) {return static_cast<std::size_t>(k.r) * width_ + k.c;};
  if (!inside(start.c, start.r) || !inside(goal.c, goal.r)) {
    return false;
  }
  std::vector<float> g(n, std::numeric_limits<float>::infinity());
  std::vector<std::int32_t> parent(n, -1);
  const auto h = [&](const Cell & k) {
      const double dx = std::abs(k.c - goal.c);
      const double dy = std::abs(k.r - goal.r);
      return static_cast<float>(std::max(dx, dy) + (std::sqrt(2.0) - 1.0) * std::min(dx, dy));
    };
  using Item = std::pair<float, std::int32_t>;
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
  g[idx(start)] = 0.0f;
  open.push({h(start), static_cast<std::int32_t>(idx(start))});
  const std::int32_t target = static_cast<std::int32_t>(idx(goal));
  while (!open.empty()) {
    const auto [f, i] = open.top();
    open.pop();
    if (i == target) {
      break;
    }
    const Cell k{i % width_, i / width_};
    if (f > g[i] + h(k) + 1e-3f) {
      continue;   // 舊的項目
    }
    for (int dr = -1; dr <= 1; ++dr) {
      for (int dc = -1; dc <= 1; ++dc) {
        if (dr == 0 && dc == 0) {
          continue;
        }
        const Cell m{k.c + dc, k.r + dr};
        if (!inside(m.c, m.r) || !freeCell(m.c, m.r)) {
          continue;
        }
        if (dr != 0 && dc != 0 && (!freeCell(k.c + dc, k.r) || !freeCell(k.c, k.r + dr))) {
          continue;   // 斜走不切牆角
        }
        const float ng = g[i] + ((dr != 0 && dc != 0) ? 1.41421356f : 1.0f);
        const std::size_t j = idx(m);
        if (ng < g[j]) {
          g[j] = ng;
          parent[j] = i;
          open.push({ng + h(m), static_cast<std::int32_t>(j)});
        }
      }
    }
  }
  if (!std::isfinite(g[static_cast<std::size_t>(target)])) {
    return false;
  }
  for (std::int32_t i = target; i >= 0; i = parent[static_cast<std::size_t>(i)]) {
    path_.push_back({i % width_, i / width_});
  }
  std::reverse(path_.begin(), path_.end());
  return true;
}

GridRoute GridRouter::route(const Vec3 & from, const Vec3 & goal)
{
  GridRoute out;
  out.next = goal;
  if (empty() || lineFree(from.x, from.y, goal.x, goal.y)) {
    path_.clear();
    has_goal_ = false;
    return out;
  }
  const Cell gk = cellOf(goal.x, goal.y);
  Cell sk = cellOf(from.x, from.y);
  if (!freeCell(sk.c, sk.r)) {
    Cell f;
    if (nearestFree(sk, f)) {
      sk = f;
    }
  }
  // 路上從現在位置看得到的最遠點（最多往後看 400 格）
  const auto visible = [&]() -> int {
      int best = -1;
      const int last = std::min<int>(static_cast<int>(path_.size()) - 1, 400);
      for (int i = 0; i <= last; ++i) {
        const Vec3 p = center(path_[static_cast<std::size_t>(i)], goal.z);
        if (lineFree(from.x, from.y, p.x, p.y)) {
          best = i;
        }
      }
      return best;
    };
  int k = -1;
  if (has_goal_ && goal_cell_.c == gk.c && goal_cell_.r == gk.r && !path_.empty()) {
    k = visible();
  }
  if (k < 0) {
    has_goal_ = plan(sk, gk);
    goal_cell_ = gk;
    if (!has_goal_) {
      out.blocked = true;
      return out;
    }
    k = visible();
    if (k < 0) {
      k = 0;   // 起點在加寬範圍裡、看不到路：先飛到路的第一格
    }
  }
  // 看得到的點之前的路丟掉（下次從這裡往後找）
  path_.erase(path_.begin(), path_.begin() + k);
  out.next = center(path_.front(), goal.z);
  out.detour = true;
  return out;
}

}  // namespace uav_px4_bt
