// 禁飛區繞行（2026-12-08，nofly.hpp）：直線不穿過就照原目標、穿過就繞角落、目標在裡面停在邊線外、自己在裡面直接飛出去；
// 模擬一台照 route() 的點等速飛，整條路都不進禁飛區
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "uav_px4_bt/nofly.hpp"

using namespace uav_px4_bt;

namespace
{
// yard 的禁飛區 Z_NOFLY_TB12（變壓器 TB1、TB2 外加 1.5 m）、儲槽
NoFlyRouter yard()
{
  NoFlyRouter r;
  r.setZones({{"Z_NOFLY_TB12", -33.5, -16.5, -3.0, 3.0}, {"Z_NOFLY_TANKS", 34.5, 45.5, 19.5, 38.5}}, 1.0);
  return r;
}

// 照 route() 每次飛 0.2 m，回傳是否到達 goal（最多 steps 次）；path 記下每一點
bool fly(const NoFlyRouter & r, Vec3 p, const Vec3 & goal, std::vector<Vec3> & path, int steps = 2000)
{
  for (int i = 0; i < steps; ++i) {
    path.push_back(p);
    const NoFlyRoute q = r.route(p, goal);
    const double dx = q.next.x - p.x, dy = q.next.y - p.y;
    const double d = std::hypot(dx, dy);
    if (std::hypot(goal.x - p.x, goal.y - p.y) < 0.1) {
      return true;
    }
    const double s = std::min(0.2, d);
    if (d > 1e-9) {
      p = {p.x + dx / d * s, p.y + dy / d * s, p.z};
    }
  }
  return false;
}
}  // namespace

TEST(NoFly, ClearPathKeepsGoal)
{
  // 直線不經過禁飛區（uav2 的南邊巡邏線）：照原目標、不繞
  const NoFlyRoute q = yard().route({5.0, -22.0, 8.0}, {22.0, -25.0, 8.0});
  EXPECT_FALSE(q.detour);
  EXPECT_DOUBLE_EQ(q.next.x, 22.0);
  EXPECT_DOUBLE_EQ(q.next.y, -25.0);
}

TEST(NoFly, PatrolLegAcrossZoneDetours)
{
  // uav1 的巡邏 W3 (−35, 6) → G1 (−25, −7.5) 斜穿過 TB1、TB2 的禁飛區：先飛西南角（外加 1 m；從起點看得到），
  // 再直飛 G1；整條路不進禁飛區、到得了
  const NoFlyRouter r = yard();
  const Vec3 from{-35.0, 6.0, 8.0}, goal{-25.0, -7.5, 8.0};
  const NoFlyRoute q = r.route(from, goal);
  EXPECT_TRUE(q.detour);
  EXPECT_EQ(q.zone, "Z_NOFLY_TB12");
  EXPECT_NEAR(q.next.x, -34.5, 1e-9);
  EXPECT_NEAR(q.next.y, -4.0, 1e-9);
  EXPECT_DOUBLE_EQ(q.next.z, 8.0);
  std::vector<Vec3> path;
  ASSERT_TRUE(fly(r, from, goal, path));
  for (const Vec3 & p : path) {
    EXPECT_TRUE(r.zoneAt(p.x, p.y).empty()) << p.x << ", " << p.y;
  }
}

TEST(NoFly, LongCrossingTakesShorterSide)
{
  // 從南邊正中間穿過去到北邊：繞東或繞西都行，只要不進去、比繞遠的那邊短
  const NoFlyRouter r = yard();
  std::vector<Vec3> path;
  ASSERT_TRUE(fly(r, {-22.0, -8.0, 8.0}, {-22.0, 8.0, 8.0}, path));
  double len = 0.0;
  for (std::size_t i = 1; i < path.size(); ++i) {
    len += std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
    EXPECT_TRUE(r.zoneAt(path[i].x, path[i].y).empty());
  }
  // 往東繞（離東邊 5.5 m）約 23 m；往西（11.5 m）約 34 m
  EXPECT_LT(len, 28.0);
}

TEST(NoFly, GoalInsideIsClampedToEdge)
{
  // track 的人走進禁飛區：停在最近的邊線外 1 m
  std::string zone;
  const Vec3 c = yard().clamp({-25.0, 2.5, 8.0}, &zone);
  EXPECT_EQ(zone, "Z_NOFLY_TB12");
  EXPECT_NEAR(c.x, -25.0, 1e-9);
  EXPECT_NEAR(c.y, 4.0, 1e-9);
  EXPECT_DOUBLE_EQ(c.z, 8.0);
  // 外面的點不動
  const Vec3 out = yard().clamp({-25.0, 10.0, 8.0});
  EXPECT_DOUBLE_EQ(out.y, 10.0);
}

TEST(NoFly, StartingInsideFliesStraightOut)
{
  // 自己已經在禁飛區裡（例如被推進去）：那一區不擋，直接飛向目標
  const NoFlyRoute q = yard().route({-25.0, 0.0, 8.0}, {-25.0, 10.0, 8.0});
  EXPECT_FALSE(q.detour);
  EXPECT_DOUBLE_EQ(q.next.y, 10.0);
}

TEST(NoFly, NoZonesNoChange)
{
  NoFlyRouter r;
  EXPECT_TRUE(r.empty());
  const NoFlyRoute q = r.route({0.0, 0.0, 8.0}, {10.0, 0.0, 8.0});
  EXPECT_FALSE(q.detour);
  EXPECT_DOUBLE_EQ(q.next.x, 10.0);
  EXPECT_DOUBLE_EQ(r.clamp({1.0, 1.0, 8.0}).x, 1.0);
}
