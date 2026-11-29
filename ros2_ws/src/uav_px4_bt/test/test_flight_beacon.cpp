// 飛行層的位置廣播：格式、鄰機表（自己的、舊的、逾時、地面上的不算）
#include <gtest/gtest.h>

#include <vector>

#include "uav_px4_bt/flight_beacon.hpp"

using namespace uav_px4_bt;

namespace
{
Beacon make(std::uint16_t sender, std::uint64_t session, std::uint32_t seq, double x)
{
  Beacon b;
  b.sender = sender;
  b.session = session;
  b.sequence = seq;
  b.airborne = true;
  b.position_valid = true;
  b.position = {x, 2.0, 5.0};
  b.velocity = {1.0, -1.0, 0.5};
  return b;
}
}  // namespace

TEST(FlightBeacon, RoundTrip)
{
  // 編碼後長度固定 50 B（版本 3）、大端序，解回來相同
  Beacon b = make(3, 0x0123456789ABCDEFull, 77, 12.5);
  b.busy = true;
  const auto bytes = encodeBeacon(b);
  ASSERT_EQ(bytes.size(), kBeaconSize);
  EXPECT_EQ(bytes[0], 0x43);
  EXPECT_EQ(bytes[1], 0x46);
  const auto d = decodeBeacon(bytes.data(), bytes.size());
  ASSERT_TRUE(d);
  EXPECT_EQ(d->sender, 3);
  EXPECT_EQ(d->session, 0x0123456789ABCDEFull);
  EXPECT_EQ(d->sequence, 77u);
  EXPECT_TRUE(d->airborne);
  EXPECT_TRUE(d->busy);
  EXPECT_FLOAT_EQ(static_cast<float>(d->position.x), 12.5f);
  EXPECT_FLOAT_EQ(static_cast<float>(d->velocity.z), 0.5f);
}

TEST(FlightBeacon, TaskHoverBit)
{
  // 任務中懸停放在 flags bit 3（2026-10-24）：大小、版本不變；舊封包（bit 3 = 0）讀成 false；鄰機表帶出去
  Beacon b = make(2, 1, 1, 0.0);
  b.busy = true;
  b.task_hover = true;
  auto bytes = encodeBeacon(b);
  ASSERT_EQ(bytes.size(), kBeaconSize);
  EXPECT_EQ(bytes[17] & 0x0F, 0x0F);       // flags：在空中、位置有效、執行中、任務中懸停
  auto d = decodeBeacon(bytes.data(), bytes.size());
  ASSERT_TRUE(d);
  EXPECT_TRUE(d->task_hover);
  bytes[17] &= static_cast<std::uint8_t>(~0x08);
  d = decodeBeacon(bytes.data(), bytes.size());
  ASSERT_TRUE(d);
  EXPECT_FALSE(d->task_hover);
  EXPECT_TRUE(d->busy);
  bytes = encodeBeacon(b);
  NeighborTable t(9);
  ASSERT_TRUE(t.receive(bytes.data(), bytes.size(), 0.0));
  const auto n = t.neighbors(0.1, 1.0);
  ASSERT_EQ(n.size(), 1u);
  EXPECT_TRUE(n[0].task_hover);
}

TEST(FlightBeacon, RejectsMalformed)
{
  // 長度、magic、版本不對、sender = 0：丟掉（CBBA 的封包送到這個埠也不會被誤認）
  auto bytes = encodeBeacon(make(3, 1, 1, 0));
  EXPECT_FALSE(decodeBeacon(bytes.data(), bytes.size() - 1));
  auto bad = bytes;
  bad[0] = 0x42;
  EXPECT_FALSE(decodeBeacon(bad.data(), bad.size()));
  bad = bytes;
  bad[2] = 9;                      // 不認得的版本
  EXPECT_FALSE(decodeBeacon(bad.data(), bad.size()));
  bad = bytes;
  bad[2] = 1;                      // 版本 1 卻是 50 B
  EXPECT_FALSE(decodeBeacon(bad.data(), bad.size()));
  const auto zero = encodeBeacon(make(0, 1, 1, 0));
  EXPECT_FALSE(decodeBeacon(zero.data(), zero.size()));
}

TEST(FlightBeacon, TableKeepsLatestPerSender)
{
  // 自己的不收；同一個 session 舊的序號丟掉；換 session（重開機）直接接受
  NeighborTable table(1);
  const auto own = encodeBeacon(make(1, 5, 1, 0));
  EXPECT_FALSE(table.receive(own.data(), own.size(), 0.0));

  const auto a = encodeBeacon(make(2, 5, 10, 1.0));
  const auto older = encodeBeacon(make(2, 5, 9, 2.0));
  const auto rebooted = encodeBeacon(make(2, 6, 0, 3.0));
  EXPECT_TRUE(table.receive(a.data(), a.size(), 0.0));
  EXPECT_FALSE(table.receive(older.data(), older.size(), 0.05));
  auto n = table.neighbors(0.1, 1.0);
  ASSERT_EQ(n.size(), 1u);
  EXPECT_DOUBLE_EQ(n[0].position.x, 1.0);
  EXPECT_NEAR(n[0].age, 0.1, 1e-9);
  EXPECT_TRUE(table.receive(rebooted.data(), rebooted.size(), 0.2));
  n = table.neighbors(0.2, 1.0);
  ASSERT_EQ(n.size(), 1u);
  EXPECT_DOUBLE_EQ(n[0].position.x, 3.0);
}

TEST(FlightBeacon, TableDropsStaleAndGrounded)
{
  // 逾時的、在地面上的、位置無效的都不給 CBF
  NeighborTable table(1);
  Beacon ground = make(3, 1, 1, 0);
  ground.airborne = false;
  Beacon invalid = make(4, 1, 1, 0);
  invalid.position_valid = false;
  for (const Beacon & b : {make(2, 1, 1, 0), ground, invalid}) {
    const auto bytes = encodeBeacon(b);
    table.receive(bytes.data(), bytes.size(), 0.0);
  }
  EXPECT_EQ(table.neighbors(0.5, 1.0).size(), 1u);
  EXPECT_TRUE(table.neighbors(1.5, 1.0).empty());
}

TEST(FlightBeacon, PatrolReservationRoundTripAndExpiry)
{
  // 版本 2（2026-11-27）：巡邏點預約（點的編號、還剩幾秒）；收端用收到的時間 + 剩下的時間當到期
  Beacon b = make(2, 1, 1, 0.0);
  b.patrol_goal = patrolPointId("G2");
  b.patrol_hold = 4.0;
  const auto bytes = encodeBeacon(b);
  const auto d = decodeBeacon(bytes.data(), bytes.size());
  ASSERT_TRUE(d);
  EXPECT_EQ(d->patrol_goal, patrolPointId("G2"));
  EXPECT_NEAR(d->patrol_hold, 4.0, 0.05);
  NeighborTable t(1);
  ASSERT_TRUE(t.receive(bytes.data(), bytes.size(), 10.0));
  auto r = t.reservations(12.0);
  ASSERT_EQ(r.size(), 1u);
  EXPECT_EQ(r[0].agent, 2);
  EXPECT_EQ(r[0].point, patrolPointId("G2"));
  EXPECT_NEAR(r[0].remain, 2.0, 0.05);
  EXPECT_TRUE(t.reservations(14.5).empty());   // 到期
  // 點名不同 → 編號不同；編號不會是 0
  EXPECT_NE(patrolPointId("G1"), patrolPointId("G2"));
  EXPECT_NE(patrolPointId(""), 0);
}

TEST(FlightBeacon, AcceptsVersion1WithoutReservation)
{
  // 版本 1（42 B，沒有預約欄位）照樣收：位置、速度照用，沒有預約
  Beacon b = make(3, 1, 1, 5.0);
  b.patrol_goal = patrolPointId("G1");
  b.patrol_hold = 5.0;
  auto bytes = encodeBeacon(b);
  bytes.resize(kBeaconSizeV1);
  bytes[2] = 1;
  const auto d = decodeBeacon(bytes.data(), bytes.size());
  ASSERT_TRUE(d);
  EXPECT_DOUBLE_EQ(d->position.x, 5.0);
  EXPECT_EQ(d->patrol_goal, 0);
}

TEST(FlightBeacon, IntentVelocityRoundTrip)
{
  // 版本 3（2026-11-29）：打算的水平速度（cm/s）解回來相同、有旗標；鄰機表帶給避碰
  Beacon b = make(3, 1, 1, 5.0);
  b.intent = {2.57, -1.03, 0.0};
  const auto bytes = encodeBeacon(b);
  const auto d = decodeBeacon(bytes.data(), bytes.size());
  ASSERT_TRUE(d);
  EXPECT_TRUE(d->has_intent);
  EXPECT_NEAR(d->intent.x, 2.57, 1e-9);
  EXPECT_NEAR(d->intent.y, -1.03, 1e-9);
  NeighborTable table(1);
  ASSERT_TRUE(table.receive(bytes.data(), bytes.size(), 10.0));
  const auto n = table.neighbors(10.05, 1.0);
  ASSERT_EQ(n.size(), 1u);
  EXPECT_TRUE(n[0].has_intent);
  EXPECT_NEAR(n[0].intent.x, 2.57, 1e-9);
}

TEST(FlightBeacon, AcceptsVersion2WithoutIntent)
{
  // 版本 2（46 B，沒有打算的速度）照樣收：預約照用，has_intent = false（避碰改用當下的速度）
  Beacon b = make(3, 1, 1, 5.0);
  b.patrol_goal = patrolPointId("G1");
  b.patrol_hold = 5.0;
  b.intent = {3.0, 0.0, 0.0};
  auto bytes = encodeBeacon(b);
  bytes.resize(kBeaconSizeV2);
  bytes[2] = 2;
  const auto d = decodeBeacon(bytes.data(), bytes.size());
  ASSERT_TRUE(d);
  EXPECT_EQ(d->patrol_goal, patrolPointId("G1"));
  EXPECT_FALSE(d->has_intent);
  bytes[2] = 3;                    // 版本 3 卻是 46 B
  EXPECT_FALSE(decodeBeacon(bytes.data(), bytes.size()));
}
