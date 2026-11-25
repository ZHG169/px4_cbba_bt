// 到場保留（2026-11-25，〈CBBA 指派、釋放與事件狀態確認設計〉第 6 節的驗證案例）：
// 被搶占清掉、平板接管保留到離開半徑或 60 s、急停保留（只算到場）並告警、失聯 10 s、原因不明寬限 5 s、
// 目前持有者的狀態過期（不確定）與失聯
#include <gtest/gtest.h>

#include <map>
#include <optional>

#include "swarm_events/presence.hpp"

using cbba_core::ReleaseReason;
using swarm_events::AgentSeen;
using swarm_events::PresenceTracker;
using swarm_events::RoleObservation;
using swarm_events::RoleState;

namespace
{
constexpr std::uint64_t kTask = 0x00C80003000000A1ULL;

// 狗 50 在任務點 (10, 0) 到場（指派 v3）
RoleObservation arrived()
{
  RoleObservation o;
  o.base = RoleState::ARRIVED;
  o.assignee = 50;
  o.assign_version = 3;
  o.site_x = 10.0;
  o.site_y = 0.0;
  return o;
}

// 狗 50 的指派 v3 結束（reason），任務回到沒人持有（v4）
RoleObservation released(ReleaseReason reason, bool known = true)
{
  RoleObservation o = arrived();
  o.base = RoleState::PLANNED;
  o.assignee = 0;
  o.assign_version = 4;
  o.has_release = known;
  o.released_executor = 50;
  o.released_version = 3;
  o.release_reason = reason;
  return o;
}

struct World
{
  std::map<std::uint16_t, AgentSeen> agents;
  auto fn()
  {
    return [this](std::uint16_t id) -> std::optional<AgentSeen> {
             const auto it = agents.find(id);
             return it == agents.end() ? std::nullopt : std::optional<AgentSeen>(it->second);
           };
  }
};
}  // namespace

TEST(Presence, PreemptedClearsArrival)
{
  // 被搶占：載具要去做新任務，立即清掉到場
  PresenceTracker p;
  World w;
  w.agents[50] = {10.5, 0.0, 0.2};
  EXPECT_EQ(p.update(kTask, arrived(), w.fn(), 0.0).state, RoleState::ARRIVED);
  const auto r = p.update(kTask, released(ReleaseReason::PREEMPTED), w.fn(), 1.0);
  EXPECT_EQ(r.state, RoleState::PLANNED);
  EXPECT_NE(r.note.find("清掉"), std::string::npos) << r.note;
  // 電量、改版、取消、執行失敗一樣
  for (const auto reason : {ReleaseReason::BATTERY_LOW, ReleaseReason::REVISION_CHANGED, ReleaseReason::TASK_CANCELLED,
      ReleaseReason::EXECUTION_FAILED})
  {
    PresenceTracker q;
    q.update(kTask, arrived(), w.fn(), 0.0);
    EXPECT_EQ(q.update(kTask, released(reason), w.fn(), 1.0).state, RoleState::PLANNED);
  }
}

TEST(Presence, ManualTakeoverKeepsUntilLeavingOrTimeout)
{
  // 平板接管：在 5 m 內、60 s 內保留；離開半徑立即清；再收到同一筆也不會回來
  PresenceTracker p;
  World w;
  w.agents[50] = {10.5, 0.0, 0.2};
  p.update(kTask, arrived(), w.fn(), 0.0);
  EXPECT_EQ(p.update(kTask, released(ReleaseReason::MANUAL_TAKEOVER), w.fn(), 1.0).state, RoleState::ARRIVED);
  EXPECT_EQ(p.update(kTask, released(ReleaseReason::MANUAL_TAKEOVER), w.fn(), 30.0).state, RoleState::ARRIVED);
  w.agents[50] = {16.0, 0.0, 0.2};   // 操作員把狗開走 6 m
  EXPECT_EQ(p.update(kTask, released(ReleaseReason::MANUAL_TAKEOVER), w.fn(), 31.0).state, RoleState::PLANNED);
  w.agents[50] = {10.5, 0.0, 0.2};
  EXPECT_EQ(p.update(kTask, released(ReleaseReason::MANUAL_TAKEOVER), w.fn(), 32.0).state, RoleState::PLANNED);
  // 一直待在現場：60 s 後清
  PresenceTracker q;
  q.update(kTask, arrived(), w.fn(), 0.0);
  EXPECT_EQ(q.update(kTask, released(ReleaseReason::MANUAL_TAKEOVER), w.fn(), 1.0).state, RoleState::ARRIVED);
  EXPECT_EQ(q.update(kTask, released(ReleaseReason::MANUAL_TAKEOVER), w.fn(), 60.5).state, RoleState::ARRIVED);
  EXPECT_EQ(q.update(kTask, released(ReleaseReason::MANUAL_TAKEOVER), w.fn(), 61.5).state, RoleState::PLANNED);
}

TEST(Presence, EmergencyStopKeepsArrivedAndAlertsOnce)
{
  // 急停：保留到場（執行中也降成到場）、安全告警一次；狀態失聯超過 10 s 才清
  PresenceTracker p;
  World w;
  w.agents[50] = {10.5, 0.0, 0.2};
  RoleObservation exec = arrived();
  exec.base = RoleState::EXECUTING;
  EXPECT_EQ(p.update(kTask, exec, w.fn(), 0.0).state, RoleState::EXECUTING);
  const auto r = p.update(kTask, released(ReleaseReason::EMERGENCY_STOP), w.fn(), 1.0);
  EXPECT_EQ(r.state, RoleState::ARRIVED);
  EXPECT_FALSE(r.alert.empty());
  const auto again = p.update(kTask, released(ReleaseReason::EMERGENCY_STOP), w.fn(), 200.0);
  EXPECT_EQ(again.state, RoleState::ARRIVED);   // 急停不限時間
  EXPECT_TRUE(again.alert.empty());
  w.agents[50].age_s = 11.0;
  EXPECT_EQ(p.update(kTask, released(ReleaseReason::EMERGENCY_STOP), w.fn(), 201.0).state, RoleState::PLANNED);
}

TEST(Presence, LostCommunicationAndUnknown)
{
  // 失聯：狀態 10 s 內保留，超過清；原因不明：寬限 5 s，期間收到明確的原因（搶占）就照它
  PresenceTracker p;
  World w;
  w.agents[50] = {10.5, 0.0, 0.2};
  p.update(kTask, arrived(), w.fn(), 0.0);
  w.agents[50].age_s = 8.0;
  EXPECT_EQ(p.update(kTask, released(ReleaseReason::LOST_COMMUNICATION), w.fn(), 8.0).state, RoleState::ARRIVED);
  w.agents[50].age_s = 10.5;
  EXPECT_EQ(p.update(kTask, released(ReleaseReason::LOST_COMMUNICATION), w.fn(), 10.5).state, RoleState::PLANNED);

  PresenceTracker u;
  w.agents[50] = {10.5, 0.0, 0.2};
  u.update(kTask, arrived(), w.fn(), 0.0);
  EXPECT_EQ(u.update(kTask, released(ReleaseReason::UNKNOWN, false), w.fn(), 1.0).state, RoleState::ARRIVED);
  EXPECT_EQ(u.update(kTask, released(ReleaseReason::UNKNOWN, false), w.fn(), 5.9).state, RoleState::ARRIVED);
  EXPECT_EQ(u.update(kTask, released(ReleaseReason::UNKNOWN, false), w.fn(), 6.1).state, RoleState::PLANNED);
  // 寬限內收到明確的搶占 → 立即清
  PresenceTracker k;
  k.update(kTask, arrived(), w.fn(), 0.0);
  EXPECT_EQ(k.update(kTask, released(ReleaseReason::UNKNOWN, false), w.fn(), 1.0).state, RoleState::ARRIVED);
  EXPECT_EQ(k.update(kTask, released(ReleaseReason::PREEMPTED), w.fn(), 2.0).state, RoleState::PLANNED);
  // 別次指派的結束紀錄不算（舊的版本）：當成原因不明
  PresenceTracker o;
  o.update(kTask, arrived(), w.fn(), 0.0);
  RoleObservation old = released(ReleaseReason::PREEMPTED);
  old.released_version = 2;
  EXPECT_EQ(o.update(kTask, old, w.fn(), 1.0).state, RoleState::ARRIVED);
}

TEST(Presence, CurrentHolderFreshness)
{
  // 目前持有者到場：狀態 1.5 s～10 s 沒更新算不確定（照樣保留、記一則）；超過 10 s 不再算到場
  PresenceTracker p;
  World w;
  w.agents[50] = {10.5, 0.0, 0.2};
  EXPECT_EQ(p.update(kTask, arrived(), w.fn(), 0.0).state, RoleState::ARRIVED);
  w.agents[50].age_s = 3.0;
  const auto r = p.update(kTask, arrived(), w.fn(), 3.0);
  EXPECT_EQ(r.state, RoleState::ARRIVED);
  EXPECT_NE(r.note.find("不確定"), std::string::npos) << r.note;
  w.agents[50].age_s = 11.0;
  EXPECT_EQ(p.update(kTask, arrived(), w.fn(), 11.0).state, RoleState::ASSIGNED);
  // 同一次指派進度退回（改版重新出發）：照進度，不保留
  PresenceTracker q;
  w.agents[50].age_s = 0.2;
  q.update(kTask, arrived(), w.fn(), 0.0);
  RoleObservation back = arrived();
  back.base = RoleState::ACTIVE;
  EXPECT_EQ(q.update(kTask, back, w.fn(), 1.0).state, RoleState::ACTIVE);
  // 接手的另一台到場 → 換成記它
  PresenceTracker h;
  h.update(kTask, arrived(), w.fn(), 0.0);
  h.update(kTask, released(ReleaseReason::MANUAL_TAKEOVER), w.fn(), 1.0);
  RoleObservation other = arrived();
  other.assignee = 51;
  other.assign_version = 5;
  w.agents[51] = {9.0, 0.0, 0.2};
  EXPECT_EQ(h.update(kTask, other, w.fn(), 20.0).state, RoleState::ARRIVED);
}
