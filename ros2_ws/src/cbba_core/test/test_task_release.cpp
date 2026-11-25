// TASK_RELEASE（2026-11-25，〈CBBA 指派、釋放與事件狀態確認設計〉）：已承擔的指派結束時，原因傳到閘道；
// 沒收到時從指派變化推定（UNKNOWN、失聯時 LOST_COMMUNICATION），之後收到明確的會蓋掉。都在模擬網路上，閘道是 200
#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "cbba_core/capabilities.hpp"
#include "cbba_core/gateway.hpp"
#include "swarm_harness.hpp"

using namespace cbba_test;

namespace
{
constexpr AgentId kGateway = 200;

Swarm makeSwarm(double takeover_p0 = 10.0)
{
  CommConfig cc;
  cc.epoch = 3;
  cc.takeover_by_priority[0] = takeover_p0;
  Swarm swarm(0.0, 1, cc);
  swarm.addGateway(kGateway);
  swarm.add(50, {0, 0, 0}, 100.0, AgentType::UGV);
  swarm.add(51, {30, 0, 0}, 100.0, AgentType::UGV);
  swarm.run(3.0);   // 開機同步
  return swarm;
}

TaskId injectOne(Gateway & gw, Swarm & swarm, const std::string & incident)
{
  InjectRequest req;
  req.incident_id = incident;
  req.role = "verify";
  req.revision = 1;
  req.task.platform = 2;
  req.task.required_caps = capBit(Capability::MOBILITY_GROUND);
  req.task.priority = 0;
  req.task.position = {10.0, 0.0, 0.0};
  req.task.value = 100.0;
  req.task.duration_sec = 30.0;
  const InjectResult r = gw.inject(req, swarm.now());
  EXPECT_EQ(r.status, InjectStatus::CREATED) << r.reason;
  return r.task_id;
}

std::uint64_t takeOn(CbbaComm & n, TaskId task)
{
  const std::uint64_t v = n.beginAssignment(task);
  EXPECT_TRUE(n.confirmAssignment(task, v, AssignState::ACTIVE));
  return v;
}
}  // namespace

TEST(TaskRelease, ExplicitReasonReachesGateway)
{
  // dog50 執行中 → 平板接管結束指派（MANUAL_TAKEOVER）→ 閘道記下：誰、哪個版本、原因，不是推定的
  Swarm swarm = makeSwarm();
  Gateway gw(swarm.node(kGateway));
  const TaskId t = injectOne(gw, swarm, "rel-1");
  swarm.run(2.0);
  ASSERT_EQ(swarm.node(50).agent().winner(t), 50);
  const std::uint64_t v = takeOn(swarm.node(50), t);
  swarm.run(1.0);
  EXPECT_FALSE(swarm.node(kGateway).lastRelease(t).has_value());
  ASSERT_TRUE(swarm.node(50).endAssignment(t, ReleaseReason::MANUAL_TAKEOVER));
  swarm.run(1.5);
  const auto rec = swarm.node(kGateway).lastRelease(t);
  ASSERT_TRUE(rec.has_value());
  EXPECT_EQ(rec->executor, 50);
  EXPECT_EQ(rec->version, v);
  EXPECT_EQ(rec->reason, ReleaseReason::MANUAL_TAKEOVER);
  EXPECT_FALSE(rec->inferred);
  EXPECT_GE(swarm.node(50).stats().releases_sent, 3);   // 錯開送 3 份
  EXPECT_EQ(swarm.node(51).lastRelease(t)->reason, ReleaseReason::MANUAL_TAKEOVER);   // 全隊都知道
}

TEST(TaskRelease, HintAndPendingAndFailure)
{
  // 原因不明的結束用節點給的提示（robot_state 的 ESTOP）；待接受的（沒承擔過）不送；執行失敗照節點給的原因
  Swarm swarm = makeSwarm();
  Gateway gw(swarm.node(kGateway));
  const TaskId t = injectOne(gw, swarm, "rel-2");
  swarm.run(2.0);
  ASSERT_EQ(swarm.node(50).agent().winner(t), 50);
  swarm.node(50).beginAssignment(t);
  ASSERT_TRUE(swarm.node(50).endAssignment(t));
  swarm.run(1.5);
  EXPECT_FALSE(swarm.node(kGateway).lastRelease(t).has_value());
  swarm.node(50).setReleaseHint(ReleaseReason::EMERGENCY_STOP);
  const std::uint64_t v = takeOn(swarm.node(50), t);
  swarm.run(0.5);
  ASSERT_TRUE(swarm.node(50).endAssignment(t));
  swarm.run(1.5);
  ASSERT_TRUE(swarm.node(kGateway).lastRelease(t).has_value());
  EXPECT_EQ(swarm.node(kGateway).lastRelease(t)->reason, ReleaseReason::EMERGENCY_STOP);
  EXPECT_EQ(swarm.node(kGateway).lastRelease(t)->version, v);
  // 再接一次、執行失敗（電量）
  swarm.node(50).setReleaseHint(ReleaseReason::UNKNOWN);
  const std::uint64_t v2 = takeOn(swarm.node(50), t);
  swarm.run(0.5);
  EXPECT_EQ(swarm.node(50).reportResult(t, false, v2, swarm.now(), 5.0, ReleaseReason::BATTERY_LOW),
    ReportCheck::ACCEPTED);
  swarm.run(1.5);
  EXPECT_EQ(swarm.node(kGateway).lastRelease(t)->reason, ReleaseReason::BATTERY_LOW);
  EXPECT_EQ(swarm.node(kGateway).lastRelease(t)->version, v2);
}

TEST(TaskRelease, MissingPacketIsInferredThenCorrected)
{
  // TASK_RELEASE 全掉：閘道看到指派換掉 → 推定 UNKNOWN（持有者還在線）；之後收到明確的 → 改成 PREEMPTED
  Swarm swarm = makeSwarm();
  Gateway gw(swarm.node(kGateway));
  const TaskId t = injectOne(gw, swarm, "rel-3");
  swarm.run(2.0);
  ASSERT_EQ(swarm.node(50).agent().winner(t), 50);
  const std::uint64_t v = takeOn(swarm.node(50), t);
  swarm.run(1.0);
  swarm.block(50, kGateway, PacketType::TASK_RELEASE);
  swarm.block(51, kGateway, PacketType::TASK_RELEASE);
  ASSERT_TRUE(swarm.node(50).endAssignment(t, ReleaseReason::PREEMPTED));
  swarm.run(2.0);
  auto rec = swarm.node(kGateway).lastRelease(t);
  ASSERT_TRUE(rec.has_value());
  EXPECT_TRUE(rec->inferred);
  EXPECT_EQ(rec->reason, ReleaseReason::UNKNOWN);
  EXPECT_EQ(rec->executor, 50);
  EXPECT_EQ(rec->version, v);
  EXPECT_GE(swarm.node(kGateway).stats().releases_inferred, 1);
  // 明確的晚到（模擬：放行之後 dog50 再送一次同一筆）
  swarm.block(50, kGateway, PacketType::TASK_RELEASE, false);
  swarm.block(51, kGateway, PacketType::TASK_RELEASE, false);
  ReleaseRecord late;
  late.executor = 50;
  late.version = v;
  late.reason = ReleaseReason::PREEMPTED;
  swarm.node(kGateway).recordRelease(t, late);
  rec = swarm.node(kGateway).lastRelease(t);
  EXPECT_FALSE(rec->inferred);
  EXPECT_EQ(rec->reason, ReleaseReason::PREEMPTED);
  // 推定的不蓋明確的
  ReleaseRecord guess = late;
  guess.reason = ReleaseReason::UNKNOWN;
  guess.inferred = true;
  EXPECT_FALSE(swarm.node(kGateway).recordRelease(t, guess));
  EXPECT_EQ(swarm.node(kGateway).lastRelease(t)->reason, ReleaseReason::PREEMPTED);
}

TEST(TaskRelease, TakeoverReportsLostCommunication)
{
  // dog50 執行中斷線 → 失聯接手（P0 3 s）撤銷 → 閘道記 LOST_COMMUNICATION、executor 50
  Swarm swarm = makeSwarm(3.0);
  Gateway gw(swarm.node(kGateway));
  const TaskId t = injectOne(gw, swarm, "rel-4");
  swarm.run(2.0);
  ASSERT_EQ(swarm.node(50).agent().winner(t), 50);
  const std::uint64_t v = takeOn(swarm.node(50), t);
  swarm.run(1.0);
  swarm.setOnline(50, false);
  swarm.run(8.0);
  const auto rec = swarm.node(kGateway).lastRelease(t);
  ASSERT_TRUE(rec.has_value());
  EXPECT_EQ(rec->executor, 50);
  EXPECT_EQ(rec->version, v);
  EXPECT_EQ(rec->reason, ReleaseReason::LOST_COMMUNICATION);
}
