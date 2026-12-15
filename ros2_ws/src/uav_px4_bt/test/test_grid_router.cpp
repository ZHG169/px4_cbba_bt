// 室內的牆：格子地圖上的繞行（GridRouter，2026-12-13，8F 室內情境）
#include <cmath>
#include <cstdint>
#include <vector>

#include <gtest/gtest.h>

#include "uav_px4_bt/grid_router.hpp"

namespace
{
using uav_px4_bt::GridRouter;
using uav_px4_bt::Vec3;

// 20 × 20 m、0.1 m 一格，原點 (0, 0)；x = 10 有一道南北向的牆，只在 y 14～16 留 2 m 的門
GridRouter wallWithDoor(double clearance)
{
  const int w = 200, h = 200;
  std::vector<std::uint8_t> occ(static_cast<std::size_t>(w) * h, 0);
  for (int r = 0; r < h; ++r) {
    const double y = (h - 1 - r + 0.5) * 0.1;
    if (y > 14.0 && y < 16.0) {
      continue;
    }
    for (int c = 100; c < 102; ++c) {   // x 10.0～10.2
      occ[static_cast<std::size_t>(r) * w + c] = 1;
    }
  }
  GridRouter g;
  g.setMap(w, h, 0.1, 0.0, 0.0, occ, clearance);
  return g;
}

// 照 route 一步一步飛過去（每次飛到 next），回傳最後的位置與途中離牆最近的 x 距離
Vec3 flyThrough(GridRouter & g, Vec3 pos, const Vec3 & goal, int max_steps, double & min_wall_gap)
{
  min_wall_gap = 1e9;
  for (int i = 0; i < max_steps; ++i) {
    const auto r = g.route(pos, goal);
    // 每次最多飛 0.5 m，照實際的飛法逐步走
    const double dx = r.next.x - pos.x, dy = r.next.y - pos.y;
    const double d = std::hypot(dx, dy);
    const double s = d > 0.5 ? 0.5 / d : 1.0;
    pos = {pos.x + dx * s, pos.y + dy * s, goal.z};
    if (pos.y <= 14.0 || pos.y >= 16.0) {
      min_wall_gap = std::min(min_wall_gap, std::min(std::abs(pos.x - 10.0), std::abs(pos.x - 10.2)));
    }
    if (std::hypot(goal.x - pos.x, goal.y - pos.y) < 1e-6) {
      break;
    }
  }
  return pos;
}
}  // namespace

TEST(GridRouter, StraightLineWhenClear)
{
  // 同一側、直線看得到：照原目標
  GridRouter g = wallWithDoor(0.5);
  const auto r = g.route({2, 2, 2}, {8, 8, 2});
  EXPECT_FALSE(r.detour);
  EXPECT_DOUBLE_EQ(r.next.x, 8.0);
}

TEST(GridRouter, GoesThroughTheDoor)
{
  // 牆的另一邊：直線被擋 → 從門（y 14～16）繞過去，途中離牆 ≥ clearance，最後到目標
  GridRouter g = wallWithDoor(0.5);
  const Vec3 goal{18, 2, 2};
  const auto r = g.route({2, 2, 2}, goal);
  EXPECT_TRUE(r.detour);
  double gap = 0.0;
  const Vec3 end = flyThrough(g, {2, 2, 2}, goal, 400, gap);
  EXPECT_NEAR(end.x, 18.0, 1e-6);
  EXPECT_NEAR(end.y, 2.0, 1e-6);
  EXPECT_GE(gap, 0.45) << "離牆最近 " << gap << " m";
}

TEST(GridRouter, DoorTooNarrowForClearanceIsBlocked)
{
  // 門 2 m、clearance 1.2 m：兩邊各加寬 1.2 m 就沒有路 → blocked（照直線飛、節點印警告）
  GridRouter g = wallWithDoor(1.2);
  const auto r = g.route({2, 2, 2}, {18, 2, 2});
  EXPECT_TRUE(r.blocked);
}

TEST(GridRouter, ClampGoalOutOfWall)
{
  // 目標在牆上 → 移到加寬範圍外最近的格子
  GridRouter g = wallWithDoor(0.5);
  bool moved = false;
  const Vec3 c = g.clamp({10.1, 5, 2}, &moved);
  EXPECT_TRUE(moved);
  EXPECT_TRUE(g.free(c.x, c.y));
  EXPECT_LT(std::abs(c.y - 5.0), 0.2);
  EXPECT_GT(std::abs(c.x - 10.1), 0.5);
}

TEST(GridRouter, StartInsideClearanceStillFindsWay)
{
  // 起點在加寬範圍裡（剛起飛、被推進去）：先找最近能飛的格子當起點，照樣找到路
  GridRouter g = wallWithDoor(0.5);
  double gap = 0.0;
  const Vec3 end = flyThrough(g, {9.8, 3, 2}, {18, 3, 2}, 400, gap);
  EXPECT_NEAR(end.x, 18.0, 1e-6);
}

TEST(GridRouter, BlockBoxAddsNoFlyZone)
{
  // 禁飛區畫進來：把門堵住 → 找不到路
  GridRouter g = wallWithDoor(0.5);
  g.blockBox(9.5, 13.5, 11.0, 16.5);
  EXPECT_TRUE(g.route({2, 2, 2}, {18, 2, 2}).blocked);
}

TEST(GridRouter, OutsideTheMapIsFree)
{
  // 地圖外不擋（室外、地圖沒畫到的地方）
  GridRouter g = wallWithDoor(0.5);
  EXPECT_TRUE(g.free(-5.0, -5.0));
  EXPECT_FALSE(g.free(10.1, 5.0));
}
