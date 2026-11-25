// L2 累積、L3 關聯、L5 事件狀態機（2026-11-23，docs/l5_l6_plan.md B 批）的單元測試：用 repo 的 registry/、site-config/yard。
// 對照 2-1 第五節階段 1 的案例：2（同一事件連續告警只有 1 個事件）、3（中信心只派 1 隻確認）、10（無人可得標 → 升級、fallback）、
// 9（告警風暴合併成區域巡查，C 批）；C 批的進度聚合（DISPATCHED → ON_SITE → EXECUTING，換人、改版後退回）；
// 值班規則 R1～R4（照伯宇 event_bridge：誤報冷卻、到不了兩次升級、判真、升級後接手與通知限頻）
#include <gtest/gtest.h>

#include <algorithm>
#include <string>
#include <vector>

#include "swarm_cbba/registry.hpp"
#include "swarm_events/event_rules.hpp"
#include "swarm_events/incident_manager.hpp"

using swarm_events::Action;
using swarm_events::DetectionIn;
using swarm_events::EventState;
using swarm_events::IncidentManager;
using swarm_events::ManagerConfig;
using swarm_events::RoleState;

namespace
{

struct Fixture
{
  swarm_cbba::Registry registry = swarm_cbba::loadRegistry(REGISTRY_DIR);
  swarm_cbba::Site site = swarm_cbba::loadSite(SITE_DIR);
  swarm_events::EventRules rules = swarm_events::loadEventRules(std::string(SITE_DIR) + "/event_rules.yaml");
};

Fixture & fx()
{
  static Fixture f;
  return f;
}

ManagerConfig config(int hour = 22, bool vlm = false)
{
  ManagerConfig c;
  c.hour_of = [hour](double) {return hour;};
  c.vlm_enabled = vlm;
  return c;
}

DetectionIn fire(double x, double y, double score = 0.9, std::uint32_t track = 0)
{
  DetectionIn d;
  d.agent_id = 3;
  d.detector = "apriltag_fire";
  d.label = "fire";
  d.source = "robot_camera:uav3";
  d.score = score;
  d.track_id = track;
  d.position_valid = true;
  d.x = x;
  d.y = y;
  return d;
}

DetectionIn person(double x, double y, double score = 0.9)
{
  DetectionIn d;
  d.agent_id = 50;
  d.detector = "person_yolo_v1";
  d.label = "person";
  d.source = "robot_camera:dog1";
  d.score = score;
  d.position_valid = true;
  d.x = x;
  d.y = y;
  return d;
}

bool has(const std::vector<Action> & acts, Action::Kind kind, const std::string & rule = "")
{
  return std::any_of(acts.begin(), acts.end(), [&](const Action & a) {
             return a.kind == kind && (rule.empty() || a.rule == rule);
           });
}

std::vector<Action> join(std::vector<Action> a, const std::vector<Action> & b)
{
  a.insert(a.end(), b.begin(), b.end());
  return a;
}

// 火警：兩筆偵測 → s ≥ theta_on（2.0）持續 1 s → CONFIRMED → 派 fire_response；回傳事件 id
std::string confirmedFire(IncidentManager & m, double x = 0.0, double y = -25.0)
{
  m.onDetection(fire(x, y), 0.0);
  m.onDetection(fire(x, y), 0.8);
  m.step(1.1);
  return m.events().begin()->first;
}

// 從 t0 開始在 (x, y) 確認一個火警，回傳這次的動作；id 放新事件的編號
std::vector<Action> fireAt(IncidentManager & m, double x, double y, double t0, std::string * id)
{
  // 一個一個呼叫：函式引數的求值順序沒有規定（gcc 從右邊算），寫在同一個 join(...) 裡時間會倒過來
  auto acts = m.onDetection(fire(x, y), t0);
  acts = join(acts, m.onDetection(fire(x, y), t0 + 0.8));
  acts = join(acts, m.step(t0 + 1.1));
  for (const auto & [eid, r] : m.events()) {
    if (!r.storm && r.x == x && r.y == y) {
      *id = eid;
    }
  }
  return acts;
}

}  // namespace

TEST(Incident, FireConfirmsAfterMinDuration)
{
  // 第一筆就 ≥ theta_on，但要持續 min_duration_s（1 s）才決定；信心高 → CONFIRMED → 派預設範本
  IncidentManager m(fx().registry, fx().site, fx().rules, config());
  EXPECT_TRUE(m.onDetection(fire(0.0, -25.0), 0.0).empty());
  ASSERT_EQ(m.events().size(), 1u);
  EXPECT_EQ(m.events().begin()->second.state, EventState::CANDIDATE);
  EXPECT_TRUE(m.step(0.5).empty());
  m.onDetection(fire(0.0, -25.0), 0.8);
  const auto acts = m.step(1.1);
  EXPECT_TRUE(has(acts, Action::Kind::DISPATCH, "fire_response"));
  EXPECT_TRUE(has(acts, Action::Kind::NOTIFY));
  const auto & rec = m.events().begin()->second;
  EXPECT_EQ(rec.state, EventState::DISPATCHED);
  EXPECT_GT(rec.confidence, 0.8);
  EXPECT_EQ(rec.plan_version, 1);
}

TEST(Incident, RepeatedAlarmsMergeIntoOneEvent)
{
  // 2-1 案例 2：同一處 5 則告警只有 1 個事件；10 m 外是另一件事；同一個 track 就算遠也是同一件
  IncidentManager m(fx().registry, fx().site, fx().rules, config());
  for (int i = 0; i < 5; ++i) {
    m.onDetection(fire(0.0 + 0.2 * i, -25.0, 0.9, 101), 0.5 * i);
  }
  ASSERT_EQ(m.events().size(), 1u);
  EXPECT_EQ(m.events().begin()->second.detections, 5u);
  m.onDetection(fire(10.0, -25.0), 2.5);
  EXPECT_EQ(m.events().size(), 2u);
  m.onDetection(fire(20.0, -25.0, 0.9, 101), 3.0);
  EXPECT_EQ(m.events().size(), 2u);
  EXPECT_DOUBLE_EQ(m.events().begin()->second.x, 20.0);   // 位置跟著最新的偵測
}

TEST(Incident, TriggerFiltersZoneAndTime)
{
  // 入侵：要在 restricted 區域、要在下班時段（trigger zone_attr restricted、time_rule off_hours）
  IncidentManager night(fx().registry, fx().site, fx().rules, config(22));
  night.onDetection(person(0.0, -25.0), 0.0);    // Z_YARD：不是 restricted
  EXPECT_TRUE(night.events().empty());
  night.onDetection(person(-10.0, 15.0), 0.0);   // Z_HV_A：restricted
  EXPECT_EQ(night.events().size(), 1u);
  IncidentManager day(fx().registry, fx().site, fx().rules, config(10));
  day.onDetection(person(-10.0, 15.0), 0.0);
  EXPECT_TRUE(day.events().empty());
  // 偵測器不認得、分數低於 min_score、label 不對 → 不算
  DetectionIn low = fire(0.0, -25.0, 0.5);
  night.onDetection(low, 0.0);
  DetectionIn wrong = fire(0.0, -25.0);
  wrong.label = "smoke";
  night.onDetection(wrong, 0.0);
  EXPECT_EQ(night.events().size(), 1u);
}

TEST(Incident, WeakEvidenceFadesAway)
{
  // 遲滯：一筆 0.86（logit 1.8 < theta_on 2.0）之後沒有新的 → 每秒乘 λ 遺忘 → < theta_off 0.5 → 取消
  IncidentManager m(fx().registry, fx().site, fx().rules, config());
  m.onDetection(fire(0.0, -25.0, 0.86), 0.0);
  m.step(3.0);
  EXPECT_EQ(m.events().begin()->second.state, EventState::CANDIDATE);
  m.step(10.0);
  EXPECT_EQ(m.events().begin()->second.state, EventState::REJECTED);
  const auto log = m.takeLog();
  EXPECT_NE(log.back().find("證據消退"), std::string::npos) << log.back();
}

TEST(Incident, VlmMediumConfidenceSendsOneDog)
{
  // 2-1 案例 3：VLM 判讀中信心 → NEEDS_CHECK → 只派 1 隻確認（入侵範本的 fallback_template single_dog_verify）
  IncidentManager m(fx().registry, fx().site, fx().rules, config(22, true));
  m.onDetection(person(-10.0, 15.0), 0.0);
  m.onDetection(person(-10.0, 15.0), 0.5);
  const auto req = m.step(2.1);
  ASSERT_TRUE(has(req, Action::Kind::VLM_REQUEST));
  const std::string id = m.events().begin()->first;
  EXPECT_EQ(m.find(id)->state, EventState::VERIFYING);
  const auto acts = m.onVlmResult(id, "confirmed", 0.5, 2.5);
  EXPECT_TRUE(has(acts, Action::Kind::DISPATCH, "single_dog_verify"));
  EXPECT_EQ(m.find(id)->rule, "single_dog_verify");
  // 之後證據變強（L2 的信心 ≥ theta_high）→ 升級成完整範本
  auto up = m.onDetection(person(-10.0, 15.0), 3.0);   // 依序呼叫（引數的求值順序沒有規定）
  up = join(up, m.onDetection(person(-10.0, 15.0), 3.5));
  EXPECT_TRUE(has(up, Action::Kind::DISPATCH, "perimeter_intrusion"));
  EXPECT_EQ(m.find(id)->rule, "perimeter_intrusion");
}

TEST(Incident, VlmRejectsOrConfirms)
{
  IncidentManager m(fx().registry, fx().site, fx().rules, config(22, true));
  m.onDetection(person(-10.0, 15.0), 0.0);
  m.onDetection(person(-10.0, 15.0), 0.5);
  m.step(2.1);
  const std::string a = m.events().begin()->first;
  m.onVlmResult(a, "rejected", 0.9, 2.5);
  EXPECT_EQ(m.find(a)->state, EventState::REJECTED);
  // 另一件（20 m 外、還在 Z_HV_A）：VLM 高信心 → 完整範本
  m.onDetection(person(10.0, 15.0), 3.0);
  m.onDetection(person(10.0, 15.0), 3.5);
  m.step(5.1);
  std::string b;
  for (const auto & [id, r] : m.events()) {
    if (id != a) {
      b = id;
    }
  }
  ASSERT_FALSE(b.empty());
  EXPECT_TRUE(has(m.onVlmResult(b, "confirmed", 0.95, 5.5), Action::Kind::DISPATCH, "perimeter_intrusion"));
}

TEST(Incident, VlmTimeoutDegradesByPriority)
{
  // P0（入侵）：VLM 逾時直接用 L2 的信心決定
  IncidentManager m(fx().registry, fx().site, fx().rules, config(22, true));
  m.onDetection(person(-10.0, 15.0), 0.0);
  m.onDetection(person(-10.0, 15.0), 0.5);
  m.step(2.1);
  EXPECT_TRUE(has(m.step(7.2), Action::Kind::DISPATCH, "perimeter_intrusion"));
  // P2（遺留物）：逾時先再送一次，還是逾時才用 L2
  IncidentManager l(fx().registry, fx().site, fx().rules, config(22, true));
  DetectionIn bag;
  bag.detector = "left_object_yolo";
  bag.label = "bag";
  bag.source = "fixed_camera:CAM-01";
  bag.score = 0.95;
  bag.position_valid = true;
  bag.x = 0.0;
  bag.y = -25.0;
  std::vector<Action> seen;
  for (int t = 0; t <= 32; ++t) {
    seen = join(seen, l.onDetection(bag, t));   // s ≥ theta_on 5 從 t = 1 起、持續 30 s → t = 31 送 VLM
  }
  ASSERT_TRUE(has(seen, Action::Kind::VLM_REQUEST));
  EXPECT_TRUE(has(l.step(38.0), Action::Kind::VLM_REQUEST));   // 第一次逾時（31 + 5 s）：再送
  EXPECT_TRUE(has(l.step(44.0), Action::Kind::DISPATCH, "left_object_check"));
}

TEST(Incident, LifecycleResolvedAndFalseAlarm)
{
  // 派遣 → 角色到場 ON_SITE → 必要角色完成 RESOLVED（optional 的空中角色沒做完也算）
  IncidentManager m(fx().registry, fx().site, fx().rules, config());
  const std::string id = confirmedFire(m);
  m.onDispatchResult(id, true, {{"aerial_overwatch", true}, {"ground_fire_verify", false}}, "", 1.2);
  m.onRoleState(id, "ground_fire_verify", RoleState::ARRIVED, "", 5.0);
  EXPECT_EQ(m.find(id)->state, EventState::ON_SITE);
  m.onRoleState(id, "ground_fire_verify", RoleState::DONE, "", 9.0);
  EXPECT_EQ(m.find(id)->state, EventState::RESOLVED);
  // 確認角色到場沒看到目標（E_TARGET_LOST）→ FALSE_ALARM
  IncidentManager f(fx().registry, fx().site, fx().rules, config());
  const std::string id2 = confirmedFire(f);
  f.onDispatchResult(id2, true, {{"ground_fire_verify", false}}, "", 1.2);
  f.onRoleState(id2, "ground_fire_verify", RoleState::FAILED, "E_TARGET_LOST", 6.0);
  EXPECT_EQ(f.find(id2)->state, EventState::FALSE_ALARM);
  // 值班也能結案
  IncidentManager o(fx().registry, fx().site, fx().rules, config());
  const std::string id3 = confirmedFire(o);
  o.resolve(id3, true, "op_test", 3.0);
  EXPECT_EQ(o.find(id3)->state, EventState::FALSE_ALARM);
}

TEST(Incident, IncidentUpdateReplans)
{
  // 閘道接受 UAV 的更新（revision 1）→ REPLAN（帶 revision、plan_version + 1）；同一個 revision 再來不重複
  IncidentManager m(fx().registry, fx().site, fx().rules, config());
  const std::string id = confirmedFire(m);
  const auto acts = m.onIncidentUpdate(id, 1, true, 6.0, -25.0, 3.0);
  ASSERT_EQ(acts.size(), 1u);
  EXPECT_EQ(acts[0].kind, Action::Kind::REPLAN);
  EXPECT_EQ(acts[0].incident_revision, 1);
  EXPECT_EQ(acts[0].plan_version, 2);
  EXPECT_DOUBLE_EQ(m.find(id)->x, 6.0);
  EXPECT_TRUE(m.onIncidentUpdate(id, 1, true, 7.0, -25.0, 4.0).empty());
}

TEST(Incident, DetectionsMovingTheTargetReplan)
{
  // 已派遣的事件，同一個 track 的偵測移動超過 retarget_m（3 m）→ REPLAN；小位移不重新展開
  IncidentManager m(fx().registry, fx().site, fx().rules, config());
  m.onDetection(fire(0.0, -25.0, 0.9, 7), 0.0);
  m.onDetection(fire(0.0, -25.0, 0.9, 7), 0.8);
  m.step(1.1);
  EXPECT_FALSE(has(m.onDetection(fire(1.0, -25.0, 0.9, 7), 2.0), Action::Kind::REPLAN));
  EXPECT_TRUE(has(m.onDetection(fire(5.0, -25.0, 0.9, 7), 3.0), Action::Kind::REPLAN, "fire_response"));
}

TEST(Incident, EscalationDispatchesFallbackChild)
{
  // 2-1 案例 10：P0 沒人接 → ESCALATED，照範本的 fallback_template 派子事件；子事件結案 → 原本的事件跟著結案
  IncidentManager m(fx().registry, fx().site, fx().rules, config());
  const std::string id = confirmedFire(m);
  const auto acts = m.onEscalate(id, "P0 10 s 沒人得標", "", 12.0);
  EXPECT_EQ(m.find(id)->state, EventState::ESCALATED);
  ASSERT_TRUE(has(acts, Action::Kind::DISPATCH, "single_dog_verify"));
  const std::string child = id + "-fb1";
  ASSERT_NE(m.find(child), nullptr);
  EXPECT_EQ(m.find(child)->parent, id);
  m.onDispatchResult(child, true, {{"verify", false}}, "", 12.5);
  m.onRoleState(child, "verify", RoleState::DONE, "", 20.0);
  EXPECT_EQ(m.find(child)->state, EventState::RESOLVED);
  EXPECT_EQ(m.find(id)->state, EventState::RESOLVED);
}

TEST(Incident, DispatchFailureEscalates)
{
  // 展開失敗（例如 FLEET_INFEASIBLE）→ ESCALATED、通知值班
  IncidentManager m(fx().registry, fx().site, fx().rules, config());
  const std::string id = confirmedFire(m);
  const auto acts = m.onDispatchResult(id, false, {}, "FLEET_INFEASIBLE", 1.2);
  EXPECT_EQ(m.find(id)->state, EventState::ESCALATED);
  EXPECT_TRUE(has(acts, Action::Kind::NOTIFY));
}

TEST(Incident, ExpiresAfterExpiresS)
{
  // fire 的 expires_s 900：決定之後 900 s 還沒結案 → EXPIRED
  IncidentManager m(fx().registry, fx().site, fx().rules, config());
  const std::string id = confirmedFire(m);
  m.step(800.0);
  EXPECT_EQ(m.find(id)->state, EventState::DISPATCHED);
  m.step(902.0);
  EXPECT_EQ(m.find(id)->state, EventState::EXPIRED);
}

TEST(Incident, SaveAndLoadKeepOpenEvents)
{
  // 存檔讀回：開著的事件、角色、編號計數都還在；結案的不存
  IncidentManager m(fx().registry, fx().site, fx().rules, config());
  const std::string id = confirmedFire(m);
  m.onDispatchResult(id, true, {{"aerial_overwatch", true}, {"ground_fire_verify", false}}, "", 1.2);
  m.onRoleState(id, "ground_fire_verify", RoleState::ARRIVED, "", 5.0);
  const std::string text = m.save();
  IncidentManager back(fx().registry, fx().site, fx().rules, config());
  back.load(text);
  ASSERT_NE(back.find(id), nullptr);
  EXPECT_EQ(back.find(id)->state, EventState::ON_SITE);
  EXPECT_EQ(back.find(id)->rule, "fire_response");
  EXPECT_EQ(back.find(id)->roles.at("ground_fire_verify").state, RoleState::ARRIVED);
  EXPECT_TRUE(back.find(id)->roles.at("aerial_overwatch").optional);
  back.onDetection(fire(30.0, -25.0), 10.0);
  EXPECT_EQ(back.events().size(), 2u);   // 新的事件編號不和讀回的重複
  back.onRoleState(id, "ground_fire_verify", RoleState::DONE, "", 11.0);
  EXPECT_EQ(back.find(id)->state, EventState::RESOLVED);
}

TEST(Incident, ProgressAggregatesAndFallsBack)
{
  // C 批：DISPATCHED → 有角色到場 ON_SITE → 有必要角色開始執行 EXECUTING → 必要角色都完成 RESOLVED；
  // optional 角色開始執行只算到場；換人（節點只算目前指派版本的進度）→ 角色退回 ASSIGNED，事件跟著退回
  IncidentManager m(fx().registry, fx().site, fx().rules, config());
  const std::string id = confirmedFire(m);
  m.onDispatchResult(id, true, {{"aerial_overwatch", true}, {"ground_fire_verify", false}}, "", 1.2);
  m.onRoleState(id, "ground_fire_verify", RoleState::ACTIVE, "", 2.0);
  EXPECT_EQ(m.find(id)->state, EventState::DISPATCHED);
  m.onRoleState(id, "aerial_overwatch", RoleState::EXECUTING, "", 3.0);
  EXPECT_EQ(m.find(id)->state, EventState::ON_SITE);
  m.onRoleState(id, "ground_fire_verify", RoleState::ARRIVED, "", 4.0);
  EXPECT_EQ(m.find(id)->state, EventState::ON_SITE);
  m.onRoleState(id, "ground_fire_verify", RoleState::EXECUTING, "", 5.0);
  EXPECT_EQ(m.find(id)->state, EventState::EXECUTING);
  // 換人：空中角色也換（兩個都沒有有效進度）→ 退回 DISPATCHED，原因寫舊進度不算
  m.onRoleState(id, "ground_fire_verify", RoleState::ASSIGNED, "", 6.0);
  m.onRoleState(id, "aerial_overwatch", RoleState::ASSIGNED, "", 6.1);
  EXPECT_EQ(m.find(id)->state, EventState::DISPATCHED);
  EXPECT_NE(m.find(id)->reason.find("舊進度不算"), std::string::npos) << m.find(id)->reason;
  m.onRoleState(id, "ground_fire_verify", RoleState::EXECUTING, "", 8.0);
  EXPECT_EQ(m.find(id)->state, EventState::EXECUTING);
  // 改版重新展開：狀態不變（角色的進度由下一份 assignments 決定）
  m.onIncidentUpdate(id, 1, true, 1.0, -25.0, 9.0);
  m.onDispatchResult(id, true, {{"aerial_overwatch", true}, {"ground_fire_verify", false}}, "", 9.1);
  EXPECT_EQ(m.find(id)->state, EventState::EXECUTING);
  m.onRoleState(id, "ground_fire_verify", RoleState::DONE, "", 12.0);
  EXPECT_EQ(m.find(id)->state, EventState::RESOLVED);
  // 失敗碼留著：之後重新指派不清掉
  IncidentManager f(fx().registry, fx().site, fx().rules, config());
  const std::string id2 = confirmedFire(f);
  f.onDispatchResult(id2, true, {{"ground_fire_verify", false}}, "", 1.2);
  f.onRoleState(id2, "ground_fire_verify", RoleState::FAILED, "E_TIMEOUT", 3.0);
  f.onRoleState(id2, "ground_fire_verify", RoleState::PLANNED, "", 3.5);
  EXPECT_EQ(f.find(id2)->roles.at("ground_fire_verify").failure_code, "E_TIMEOUT");
  EXPECT_EQ(f.find(id2)->state, EventState::DISPATCHED);
}

TEST(Incident, AlarmStormMergesIntoZonePatrol)
{
  // 2-1 案例 9：Z_YARD 同時 3 件派遣中（上限 3）→ 第 4 件起不各自派，合併成一次區域巡查（zone_patrol）、通知值班；
  // 之後同區的告警併進同一個巡查；巡查結案 → 併進來的事件一起結案。別區（Z_HV_A）不受影響
  IncidentManager m(fx().registry, fx().site, fx().rules, config());
  std::string a, b, c, d, e, hv;
  EXPECT_TRUE(has(fireAt(m, 0.0, -25.0, 0.0, &a), Action::Kind::DISPATCH, "fire_response"));
  EXPECT_TRUE(has(fireAt(m, 10.0, -25.0, 2.0, &b), Action::Kind::DISPATCH, "fire_response"));
  EXPECT_TRUE(has(fireAt(m, 20.0, -25.0, 4.0, &c), Action::Kind::DISPATCH, "fire_response"));
  const auto acts = fireAt(m, 0.0, -32.0, 6.0, &d);
  EXPECT_TRUE(has(acts, Action::Kind::DISPATCH, "zone_patrol"));
  EXPECT_FALSE(has(acts, Action::Kind::DISPATCH, "fire_response"));
  EXPECT_TRUE(has(acts, Action::Kind::NOTIFY));
  ASSERT_EQ(m.find(d)->state, EventState::MERGED);
  const std::string storm = m.find(d)->merged_into;
  ASSERT_NE(m.find(storm), nullptr);
  EXPECT_TRUE(m.find(storm)->storm);
  EXPECT_EQ(m.find(storm)->zone, "Z_YARD");
  EXPECT_EQ(m.find(storm)->rule, "zone_patrol");
  EXPECT_EQ(m.find(storm)->state, EventState::DISPATCHED);
  // 同區再來一件：併進同一個巡查，不再派
  const auto more = fireAt(m, 15.0, -32.0, 8.0, &e);
  EXPECT_FALSE(has(more, Action::Kind::DISPATCH));
  EXPECT_EQ(m.find(e)->merged_into, storm);
  EXPECT_EQ(m.find(storm)->merged.size(), 2u);
  // 別區照常
  EXPECT_TRUE(has(fireAt(m, -10.0, 15.0, 10.0, &hv), Action::Kind::DISPATCH, "fire_response"));
  EXPECT_EQ(m.find(hv)->zone, "Z_HV_A");
  // 存檔讀回：合併關係還在
  IncidentManager back(fx().registry, fx().site, fx().rules, config());
  back.load(m.save());
  EXPECT_TRUE(back.find(storm)->storm);
  EXPECT_EQ(back.find(d)->merged_into, storm);
  EXPECT_EQ(back.find(storm)->merged.size(), 2u);
  // 巡查完成 → 併進來的都結案；原本 3 件不受影響
  m.onDispatchResult(storm, true, {{"area_patroller", false}}, "", 11.0);
  m.onRoleState(storm, "area_patroller", RoleState::DONE, "", 30.0);
  EXPECT_EQ(m.find(storm)->state, EventState::RESOLVED);
  EXPECT_EQ(m.find(d)->state, EventState::RESOLVED);
  EXPECT_EQ(m.find(e)->state, EventState::RESOLVED);
  EXPECT_EQ(m.find(a)->state, EventState::DISPATCHED);
  // 上限 0 = 不合併
  ManagerConfig off = config();
  off.storm_max_per_zone = 0;
  IncidentManager n(fx().registry, fx().site, fx().rules, off);
  std::string id;
  for (int i = 0; i < 5; ++i) {
    EXPECT_TRUE(has(fireAt(n, 6.0 * i, -25.0, 2.0 * i, &id), Action::Kind::DISPATCH, "fire_response")) << i;
  }
}

TEST(Incident, FalseAlarmCoolsDownTheSpot)
{
  // R1（伯宇 11/18 定案）：誤報後同一處冷卻 false_alarm_cooldown_s：期間同類型的偵測只記錄、不開事件；別處、別的類型照常；
  // 冷卻過了照常開新事件。事件結束時發 CANCEL（節點取消還開著的角色任務）
  ManagerConfig c = config();
  c.false_alarm_cooldown_s = 60.0;
  IncidentManager m(fx().registry, fx().site, fx().rules, c);
  const std::string id = confirmedFire(m);
  const auto fin = m.resolve(id, true, "op_test", 2.0);
  EXPECT_TRUE(has(fin, Action::Kind::CANCEL));
  ASSERT_EQ(m.cooldowns().size(), 1u);
  m.onDetection(fire(0.5, -25.0), 10.0);
  m.onDetection(fire(0.5, -25.0), 10.5);
  EXPECT_EQ(m.events().size(), 1u);                     // 冷卻中：沒有新事件
  EXPECT_EQ(m.cooldowns().front().suppressed, 2);
  m.onDetection(fire(10.0, -25.0), 11.0);               // 10 m 外：照常
  EXPECT_EQ(m.events().size(), 2u);
  m.step(70.0);                                         // 冷卻過了
  EXPECT_TRUE(m.cooldowns().empty());
  m.onDetection(fire(0.5, -25.0), 71.0);
  EXPECT_EQ(m.events().size(), 3u);
  // 存檔讀回：冷卻還在
  IncidentManager k(fx().registry, fx().site, fx().rules, c);
  const std::string id2 = confirmedFire(k);
  k.resolve(id2, true, "op_test", 2.0);
  IncidentManager back(fx().registry, fx().site, fx().rules, c);
  back.load(k.save());
  ASSERT_EQ(back.cooldowns().size(), 1u);
  back.onDetection(fire(0.0, -25.0), 5.0);
  EXPECT_TRUE(back.events().empty());
}

TEST(Incident, UnreachableTwiceEscalatesAndCancels)
{
  // R2：同一個事件的載具到不了累計 2 次（不分哪一台）→ ESCALATED（原因 UNREACHABLE）、CANCEL、不再派；之後的 fallback 不派子事件
  IncidentManager m(fx().registry, fx().site, fx().rules, config());
  const std::string id = confirmedFire(m);
  m.onDispatchResult(id, true, {{"aerial_overwatch", true}, {"ground_fire_verify", false}}, "", 1.2);
  EXPECT_FALSE(has(m.onRoleState(id, "ground_fire_verify", RoleState::FAILED, "E_UNREACHABLE", 5.0),
    Action::Kind::CANCEL));
  EXPECT_EQ(m.find(id)->state, EventState::DISPATCHED);
  m.onRoleState(id, "ground_fire_verify", RoleState::ASSIGNED, "", 6.0);   // 別隻狗接手
  const auto acts = m.onRoleState(id, "ground_fire_verify", RoleState::FAILED, "E_TIMEOUT", 9.0);
  EXPECT_TRUE(has(acts, Action::Kind::CANCEL));
  EXPECT_EQ(m.find(id)->state, EventState::ESCALATED);
  EXPECT_NE(m.find(id)->reason.find("UNREACHABLE"), std::string::npos);
  EXPECT_FALSE(has(m.onEscalate(id, "fallback_request", "", 12.0), Action::Kind::DISPATCH));
  EXPECT_EQ(m.find(id + "-fb1"), nullptr);
  // 有人接手也不回到 DISPATCHED（不再派）
  m.onRoleState(id, "ground_fire_verify", RoleState::ASSIGNED, "", 13.0);
  EXPECT_EQ(m.find(id)->state, EventState::ESCALATED);
}

TEST(Incident, EscalatedWithoutFallbackRecoversAndThrottlesNotices)
{
  // R4：沒有 fallback 範本的升級（只通知值班）之後有載具接手 → 回到 DISPATCHED；升級中又有偵測，通知最多每 30 s 一則
  IncidentManager m(fx().registry, fx().site, fx().rules, config());
  // 帶 track_id：之後隔很久的偵測也併進同一個事件（關聯的 dt_s 只管沒有 track 的）
  m.onDetection(fire(0.0, -25.0, 0.9, 5), 0.0);
  m.onDetection(fire(0.0, -25.0, 0.9, 5), 0.8);
  m.step(1.1);
  const std::string id = m.events().begin()->first;
  m.onDispatchResult(id, true, {{"aerial_overwatch", true}, {"ground_fire_verify", false}}, "", 1.2);
  // fallback 給和派遣規則一樣的名稱 = 沒有可以降級的（只通知值班）
  m.onEscalate(id, "P0 沒人接", "fire_response", 12.0);
  EXPECT_EQ(m.find(id)->state, EventState::ESCALATED);
  EXPECT_TRUE(m.find(id)->escalated_recoverable);
  EXPECT_FALSE(has(m.onDetection(fire(0.0, -25.0, 0.9, 5), 20.0), Action::Kind::NOTIFY));   // 升級後 8 s：不通知
  EXPECT_TRUE(has(m.onDetection(fire(0.0, -25.0, 0.9, 5), 43.0), Action::Kind::NOTIFY));    // 31 s：通知
  EXPECT_FALSE(has(m.onDetection(fire(0.0, -25.0, 0.9, 5), 50.0), Action::Kind::NOTIFY));
  EXPECT_EQ(m.events().size(), 1u);
  const auto back = m.onRoleState(id, "ground_fire_verify", RoleState::ASSIGNED, "", 55.0);
  EXPECT_TRUE(has(back, Action::Kind::NOTIFY));
  EXPECT_EQ(m.find(id)->state, EventState::DISPATCHED);
}

TEST(Incident, OperatorConfirmsReal)
{
  // R3：值班判真：派遣中才有效；預設留在現場、通知；upgrade_on_real 時中信心的確認任務加派完整範本
  IncidentManager m(fx().registry, fx().site, fx().rules, config());
  const std::string id = confirmedFire(m);
  const auto acts = m.confirmReal(id, "op_test", 3.0);
  EXPECT_TRUE(has(acts, Action::Kind::NOTIFY));
  EXPECT_FALSE(has(acts, Action::Kind::DISPATCH));
  EXPECT_TRUE(m.find(id)->verified_real);
  EXPECT_EQ(m.find(id)->state, EventState::DISPATCHED);
  m.resolve(id, false, "op_test", 4.0);
  EXPECT_TRUE(m.confirmReal(id, "op_test", 5.0).empty());   // 結案了：不適用
  // 中信心（VLM 0.5）先派 1 隻確認 → 判真 → 加派 perimeter_intrusion
  ManagerConfig c = config(22, true);
  c.upgrade_on_real = true;
  IncidentManager v(fx().registry, fx().site, fx().rules, c);
  v.onDetection(person(-10.0, 15.0), 0.0);
  v.onDetection(person(-10.0, 15.0), 0.5);
  v.step(2.1);
  const std::string pid = v.events().begin()->first;
  v.onVlmResult(pid, "uncertain", 0.5, 2.5);
  ASSERT_EQ(v.find(pid)->rule, "single_dog_verify");
  EXPECT_TRUE(has(v.confirmReal(pid, "op_test", 10.0), Action::Kind::DISPATCH, "perimeter_intrusion"));
  EXPECT_EQ(v.find(pid)->rule, "perimeter_intrusion");
}
