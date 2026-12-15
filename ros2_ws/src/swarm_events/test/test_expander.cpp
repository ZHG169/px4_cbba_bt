// L6 範本展開器（2026-11-23，docs/l5_l6_plan.md A 批）的單元測試：用 repo 的 registry/ 與 site-config/yard。
// 回歸：perimeter_intrusion、fire_response、single_dog_verify 展開的結果要和 itest group 原本寫死的假 Planner 範本
// （docker/itest/itest.py 的 TEMPLATES、G7 的 verify）一樣：角色、平台、能力、optional、skip_satisfies、位置偏移、
// precedence、distinct、all-or-nothing、sync_window、steps（wait_for、sync、參數）。fallback_template、expires 是新加的
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "swarm_cbba/registry.hpp"
#include "swarm_events/event_rules.hpp"
#include "swarm_events/expander.hpp"

using swarm_events::EventRules;
using swarm_events::ExpandOptions;
using swarm_events::Incident;
using swarm_events::Plan;
using swarm_events::PlannedRole;

namespace
{

struct Fixture
{
  swarm_cbba::Registry registry = swarm_cbba::loadRegistry(REGISTRY_DIR);
  swarm_cbba::Site site = swarm_cbba::loadSite(SITE_DIR);
  EventRules rules = swarm_events::loadEventRules(std::string(SITE_DIR) + "/event_rules.yaml");
};

Fixture & fx()
{
  static Fixture f;
  return f;
}

Incident incident(const std::string & type, double x, double y, const std::string & id = "ev_1")
{
  Incident inc;
  inc.event_id = id;
  inc.event_type = type;
  inc.x = x;
  inc.y = y;
  return inc;
}

// 名稱收 const char *：收 std::string 時呼叫端會產生暫時物件，gcc 14 誤報 -Wdangling-reference
const PlannedRole & role(const Plan & plan, const char * name)
{
  for (const auto & r : plan.roles) {
    if (r.role == name) {
      return r;
    }
  }
  throw std::runtime_error(std::string("沒有角色 ") + name);
}

YAML::Node steps(const PlannedRole & r)
{
  return YAML::Load(r.spec)["steps"];
}

std::string writeRules(const std::string & body)
{
  const std::string path = ::testing::TempDir() + "/event_rules_test.yaml";
  std::ofstream(path) << "schema_version: \"1.0\"\nrules:\n" << body;
  return path;
}

}  // namespace

TEST(EventRules, YardRulesLoadClean)
{
  // yard 的規則：和註冊表、場域一致；event_types.yaml 的每個 default_rule 都有規則
  const auto errors = swarm_events::checkEventRules(fx().rules, fx().registry, &fx().site);
  EXPECT_TRUE(errors.empty()) << errors.front();
  for (const char * name : {"perimeter_intrusion", "fire_response", "single_dog_verify", "smoke_check",
      "thermal_check", "left_object_check", "zone_patrol"})
  {
    EXPECT_NE(fx().rules.rule(name), nullptr) << name;
  }
}

TEST(EventRules, BadRulesReported)
{
  // 不認得的角色、wait_for 指到不存在的角色、fallback 不存在、不認得的動作 → 都列出來
  const auto path = writeRules(
    "  broken:\n"
    "    fallback_template: nope\n"
    "    roles:\n"
    "      - role: not_a_role\n"
    "        platform: quadruped\n"
    "        steps:\n"
    "          - {action: fly_away}\n"
    "          - {action: inspect, wait_for: [{role: ghost, milestone: arrived}]}\n");
  const auto rules = swarm_events::loadEventRules(path);
  const auto errors = swarm_events::checkEventRules(rules, fx().registry, &fx().site);
  const auto has = [&errors](const std::string & needle) {
      for (const auto & e : errors) {
        if (e.find(needle) != std::string::npos) {
          return true;
        }
      }
      return false;
    };
  EXPECT_TRUE(has("not_a_role"));
  EXPECT_TRUE(has("fallback_template nope"));
  EXPECT_TRUE(has("fly_away"));
  EXPECT_TRUE(has("ghost"));
}

TEST(Expander, IntrusionMatchesItestTemplate)
{
  // 回歸（itest 的 perimeter_intrusion）：空地的事件（Z_YARD 沒有觀察點）→ 位置 = 事件＋偏移
  const Plan plan = swarm_events::expand(incident("perimeter_intrusion", -20.0, 8.0), fx().rules, fx().registry,
      fx().site);
  ASSERT_TRUE(plan.ok) << plan.code << " " << plan.reason;
  ASSERT_EQ(plan.roles.size(), 4u);
  const auto & air = role(plan, "aerial_overwatch");
  const auto & front = role(plan, "front");
  const auto & rear = role(plan, "rear");
  const auto & obs = role(plan, "observer");
  EXPECT_EQ(air.platform_code, 1);
  EXPECT_EQ(front.platform_code, 2);
  EXPECT_EQ(obs.platform_code, 0);
  EXPECT_EQ(air.required_capabilities, (std::vector<std::string>{"mobility_air", "rgb_camera"}));
  EXPECT_EQ(front.required_capabilities, (std::vector<std::string>{"mobility_ground", "rgb_camera"}));
  EXPECT_EQ(obs.required_capabilities, (std::vector<std::string>{"rgb_camera"}));
  EXPECT_TRUE(air.optional && air.skip_satisfies);
  EXPECT_FALSE(front.optional);
  EXPECT_DOUBLE_EQ(front.x, -17.0);
  EXPECT_DOUBLE_EQ(rear.x, -23.0);
  EXPECT_DOUBLE_EQ(obs.y, 2.0);
  EXPECT_EQ(air.precedence, 0);
  EXPECT_EQ(front.precedence, 0b1);
  EXPECT_EQ(rear.precedence, 0b1);
  EXPECT_EQ(obs.precedence, 0);
  for (const auto & r : plan.roles) {
    EXPECT_TRUE(r.all_or_nothing);
    EXPECT_EQ(r.distinct_agent_set, 0b0110);
    EXPECT_EQ(r.sync_window_s, 15);
    EXPECT_EQ(r.priority, 0);
    EXPECT_EQ(r.role_count, 4);
  }
  // steps：front 的 inspect 等 role 0 的 target_localized、會合 front_rear；speak 的範本；go_to 填了觀察點
  const auto fs = steps(front);
  ASSERT_EQ(fs.size(), 3u);
  EXPECT_EQ(fs[0]["action"].as<std::string>(), "go_to");
  EXPECT_DOUBLE_EQ(fs[0]["location"]["x"].as<double>(), -17.0);
  EXPECT_EQ(fs[1]["action"].as<std::string>(), "inspect");
  EXPECT_EQ(fs[1]["object"].as<std::string>(), "person");
  EXPECT_EQ(fs[1]["params"]["duration_s"].as<int>(), 3);
  EXPECT_EQ(fs[1]["wait_for"][0]["role_index"].as<int>(), 0);
  EXPECT_EQ(fs[1]["wait_for"][0]["milestone"].as<std::string>(), "target_localized");
  EXPECT_EQ(fs[1]["sync"].as<std::string>(), "front_rear");
  EXPECT_EQ(fs[2]["params"]["template"].as<std::string>(), "intrusion_warning");
  EXPECT_EQ(YAML::Load(front.spec)["template"].as<std::string>(), "perimeter_intrusion");
  EXPECT_EQ(steps(air)[1]["action"].as<std::string>(), "track");
  // 2026-12-02（M3 追蹤交接）：duration_s 是上限（後一棒看到目標就交接），值照 2-1b 範本的 30（12/04）；
  // 2026-12-13：交接就是角色的終點，不再接 return_to_dock（回程交給平台，免得被 O3 在回程中略過）
  EXPECT_EQ(steps(air)[1]["params"]["duration_s"].as<int>(), 30);
  ASSERT_EQ(steps(air).size(), 2u);
}

TEST(Expander, FireMatchesItestTemplate)
{
  // 回歸（itest 的 fire_response）：空中 optional 在事件 +2 m、地面在事件上；report_policy 寫進每個角色
  const Plan plan = swarm_events::expand(incident("fire", 20.0, -25.0), fx().rules, fx().registry, fx().site);
  ASSERT_TRUE(plan.ok) << plan.code << " " << plan.reason;
  ASSERT_EQ(plan.roles.size(), 2u);
  const auto & air = role(plan, "aerial_overwatch");
  const auto & gnd = role(plan, "ground_fire_verify");
  EXPECT_TRUE(air.optional && air.skip_satisfies);
  EXPECT_DOUBLE_EQ(air.y, -23.0);
  EXPECT_DOUBLE_EQ(gnd.x, 20.0);
  EXPECT_EQ(gnd.platform_code, 2);
  EXPECT_FALSE(gnd.all_or_nothing);
  EXPECT_EQ(gnd.distinct_agent_set, 0);
  const auto policy = YAML::Load(gnd.spec)["report_policy"];
  EXPECT_EQ(policy["channels"][0].as<std::string>(), "gcs");
  EXPECT_EQ(policy["channels"][1].as<std::string>(), "operator");
  EXPECT_EQ(policy["required_findings"][0].as<std::string>(), "image");
  EXPECT_EQ(steps(gnd)[1]["object"].as<std::string>(), "fire");
  EXPECT_TRUE(steps(air)[1]["params"]["stream"].as<bool>());
  EXPECT_EQ(gnd.priority, 0);
}

TEST(Expander, SingleDogVerifyIsTheFallback)
{
  // 回歸（itest 的 fallback：G5 → G7 單狗確認）：一個限狗的角色；檢查的對象是事件類型的主體
  ExpandOptions opt;
  opt.rule = "single_dog_verify";
  const Plan fire = swarm_events::expand(incident("fire", 0.0, -25.0), fx().rules, fx().registry, fx().site, opt);
  ASSERT_TRUE(fire.ok) << fire.reason;
  ASSERT_EQ(fire.roles.size(), 1u);
  EXPECT_EQ(fire.roles[0].role, "verify");
  EXPECT_EQ(fire.roles[0].platform_code, 2);
  EXPECT_EQ(fire.roles[0].role_count, 1);
  EXPECT_EQ(steps(fire.roles[0])[1]["object"].as<std::string>(), "fire");
  const Plan intr = swarm_events::expand(incident("perimeter_intrusion", 0.0, -25.0), fx().rules, fx().registry,
      fx().site, opt);
  ASSERT_TRUE(intr.ok) << intr.reason;
  EXPECT_EQ(steps(intr.roles[0])[1]["object"].as<std::string>(), "person");
  // 入侵與火警的規則都把它當降級範本
  EXPECT_EQ(role(swarm_events::expand(incident("fire", 0.0, -25.0), fx().rules, fx().registry, fx().site),
    "ground_fire_verify").fallback_template, "single_dog_verify");
}

TEST(Expander, PoiInIncidentZone)
{
  // 事件在 Z_HV_A 裡：front、rear 用那個區域、狗的觀察點；空中照事件位置（UAV 可以進）
  const Plan plan = swarm_events::expand(incident("perimeter_intrusion", -10.0, 15.0), fx().rules, fx().registry,
      fx().site);
  ASSERT_TRUE(plan.ok) << plan.reason;
  EXPECT_EQ(plan.zone, "Z_HV_A");
  EXPECT_EQ(role(plan, "front").location_source, "poi:OBS_HV_A_FRONT");
  EXPECT_EQ(role(plan, "rear").location_source, "poi:OBS_HV_A_REAR");
  EXPECT_DOUBLE_EQ(role(plan, "front").y, 7.5);
  EXPECT_DOUBLE_EQ(role(plan, "aerial_overwatch").y, 15.0);
}

TEST(Expander, PreflightMovesRestrictedRoleOutOfZone)
{
  // 限狗的角色的觀察點落在禁狗區（Z_NODOG_TB34：TB3、TB4 外加 1.5 m；2026-12-08 起高壓區本身不禁狗）→ 移到最近的可達點；
  // 不限平台的照原位置
  const Plan plan = swarm_events::expand(incident("left_object", -10.0, 0.0), fx().rules, fx().registry, fx().site);
  ASSERT_TRUE(plan.ok) << plan.reason;
  const auto & r = plan.roles.front();
  EXPECT_NE(r.location_source.find("anchor"), std::string::npos) << r.location_source;
  EXPECT_NE(r.location_source.find("Z_NODOG_TB34"), std::string::npos) << r.location_source;
  EXPECT_TRUE(swarm_events::forbiddenZone(fx().site, "quadruped", r.x, r.y).empty());
  // 最近的可達點：觀察點（事件位置＋範本的偏移 = (−7, 0)）在禁狗區裡（只有 6 m 寬，y −3～3）→ 移到離它 ≤ 半寬 3 m
  // ＋離邊線 kZoneClearance＋找點的間隔 0.5 m（2026-11-30 離邊線從 0.5 改成 0.8 m）
  EXPECT_LE(std::hypot(r.x - -7.0, r.y - 0.0), 3.0 + swarm_events::kZoneClearance + 0.5 + 1e-6) << r.x << ", " << r.y;
  EXPECT_DOUBLE_EQ(steps(r)[0]["location"]["x"].as<double>(), r.x);   // go_to 填的是移過的點
  // 入侵的 observer（any，事件位置往南 6 m）在禁狗區裡照原位置
  const Plan intr = swarm_events::expand(incident("perimeter_intrusion", -5.0, 6.0), fx().rules, fx().registry,
      fx().site);
  ASSERT_TRUE(intr.ok);
  EXPECT_FALSE(swarm_events::forbiddenZone(fx().site, "quadruped", role(intr, "observer").x,
    role(intr, "observer").y).empty());
  EXPECT_EQ(role(intr, "observer").location_source, "incident");
}

TEST(Expander, NearestAssetAndCapabilityTemplates)
{
  // 2026-12-10（s4：狗各有專長）：locate: asset 的事件，自動流程用偵測位置找最近的設備（10 m 內）；
  // gas_check 要 gas_sensor、gauge_read 要 zoom——yard 的機隊沒有 → FLEET_INFEASIBLE；給 dog2（51）zoom、dog3（52）gas_sensor 就能展開
  EXPECT_EQ(swarm_events::nearestAsset(fx().site, -19.5, 0.8), "machine:TB2");
  EXPECT_EQ(swarm_events::nearestAsset(fx().site, 0.0, -45.0), "");   // 圍牆邊，10 m 內沒有設備
  Incident gauge = incident("gauge_anomaly", -19.5, 0.8, "ev_g");
  gauge.asset = swarm_events::nearestAsset(fx().site, gauge.x, gauge.y);
  Incident gas = incident("gas_leak", -18.0, 6.0, "ev_s");
  EXPECT_EQ(swarm_events::expand(gauge, fx().rules, fx().registry, fx().site).code, "FLEET_INFEASIBLE");
  EXPECT_EQ(swarm_events::expand(gas, fx().rules, fx().registry, fx().site).code, "FLEET_INFEASIBLE");
  swarm_cbba::Registry reg = fx().registry;
  for (auto & r : reg.robots) {
    if (r.id == 51) {
      r.capabilities.push_back("zoom");
    }
    if (r.id == 52) {
      r.capabilities.push_back("gas_sensor");
    }
  }
  const Plan pg = swarm_events::expand(gauge, fx().rules, reg, fx().site);
  ASSERT_TRUE(pg.ok) << pg.code << " " << pg.reason;
  EXPECT_EQ(role(pg, "gauge_reader").location_source, "asset:machine:TB2");
  EXPECT_NE(role(pg, "gauge_reader").spec.find("\"mode\":\"zoom\""), std::string::npos) << role(pg, "gauge_reader").spec;
  const Plan ps = swarm_events::expand(gas, fx().rules, reg, fx().site);
  ASSERT_TRUE(ps.ok) << ps.code << " " << ps.reason;
  EXPECT_EQ(role(ps, "gas_checker").required_capabilities,
    (std::vector<std::string>{"mobility_ground", "gas_sensor"}));
}

TEST(Expander, AssetUsesObservationPose)
{
  // thermal_check 用設備的觀察姿態；yard 的機隊沒有熱像儀 → 機隊可行性不通過
  Incident inc = incident("thermal_anomaly", -20.0, 15.0);
  inc.asset = "machine:TA2";
  const Plan plan = swarm_events::expand(inc, fx().rules, fx().registry, fx().site);
  EXPECT_FALSE(plan.ok);
  EXPECT_EQ(plan.code, "FLEET_INFEASIBLE");
  ASSERT_FALSE(plan.roles.empty());
  EXPECT_EQ(plan.roles.front().location_source, "asset:machine:TA2");
  EXPECT_DOUBLE_EQ(plan.roles.front().y, 7.5);   // 狗的觀察姿態，不是設備本身
  inc.asset = "machine:NOPE";
  EXPECT_EQ(swarm_events::expand(inc, fx().rules, fx().registry, fx().site).code, "BAD_LOCATION");
}

TEST(Expander, FleetFeasibilityUsesAvailableAgents)
{
  // 只有無人機可用：入侵的 front 是必要角色 → FLEET_INFEASIBLE；只有狗可用：空中 optional 只警告
  ExpandOptions only_uav;
  only_uav.available = {1, 2, 3};
  const Plan a = swarm_events::expand(incident("perimeter_intrusion", -20.0, 8.0), fx().rules, fx().registry,
      fx().site, only_uav);
  EXPECT_FALSE(a.ok);
  EXPECT_EQ(a.code, "FLEET_INFEASIBLE");
  ExpandOptions only_dogs;
  only_dogs.available = {50, 51, 52};
  const Plan b = swarm_events::expand(incident("perimeter_intrusion", -20.0, 8.0), fx().rules, fx().registry,
      fx().site, only_dogs);
  ASSERT_TRUE(b.ok) << b.reason;
  bool warned = false;
  for (const auto & w : b.warnings) {
    warned = warned || (w.find("aerial_overwatch") != std::string::npos && w.find("NO_CAPABLE") != std::string::npos);
  }
  EXPECT_TRUE(warned);
}

TEST(Expander, CommitRadiusFromRules)
{
  // 搶占的 commit_radius_m、preempt_margin_pct（2026-12-11）：規則有寫就帶到角色（再由 event_manager 填進 inject_task），
  // 沒寫是 0；yard 的巡檢需求範本到點前 3 m 內不被搶
  ExpandOptions opt;
  opt.rule = "inspection_point_ground";
  const Plan plan = swarm_events::expand(incident("ground_inspection_request", 10.0, -5.0), fx().rules, fx().registry,
      fx().site, opt);
  ASSERT_TRUE(plan.ok) << plan.code << " " << plan.reason;
  EXPECT_DOUBLE_EQ(role(plan, "inspector").commit_radius_m, 3.0);
  const Plan fire = swarm_events::expand(incident("fire", 10.0, -5.0), fx().rules, fx().registry, fx().site);
  ASSERT_TRUE(fire.ok) << fire.reason;
  for (const auto & r : fire.roles) {
    EXPECT_DOUBLE_EQ(r.commit_radius_m, 0.0) << r.role;
  }
  const auto rules = swarm_events::loadEventRules(writeRules(
    "  margin:\n"
    "    roles:\n"
    "      - role: inspector\n"
    "        platform: quadruped\n"
    "        required_capabilities: [mobility_ground, rgb_camera]\n"
    "        commit_radius_m: 2.5\n"
    "        preempt_margin_pct: 20\n"
    "        steps:\n"
    "          - {action: go_to}\n"));
  ExpandOptions o2;
  o2.rule = "margin";
  const Plan p2 = swarm_events::expand(incident("fire", 0.0, 0.0), rules, fx().registry, fx().site, o2);
  ASSERT_TRUE(p2.ok) << p2.reason;
  EXPECT_DOUBLE_EQ(p2.roles[0].commit_radius_m, 2.5);
  EXPECT_EQ(p2.roles[0].preempt_margin_pct, 20);
}

TEST(Expander, EnduranceWarning)
{
  // 作業時間超過 UAV 的續航（900 s）→ 只警告，不擋
  const auto path = writeRules(
    "  long_watch:\n"
    "    roles:\n"
    "      - role: aerial_overwatch\n"
    "        platform: uav\n"
    "        required_capabilities: [mobility_air, rgb_camera]\n"
    "        service_time_s: 2000\n"
    "        steps:\n"
    "          - {action: go_to}\n");
  const auto rules = swarm_events::loadEventRules(path);
  ExpandOptions opt;
  opt.rule = "long_watch";
  const Plan plan = swarm_events::expand(incident("fire", 0.0, 0.0), rules, fx().registry, fx().site, opt);
  ASSERT_TRUE(plan.ok) << plan.reason;
  bool warned = false;
  for (const auto & w : plan.warnings) {
    warned = warned || w.find("ENDURANCE") != std::string::npos;
  }
  EXPECT_TRUE(warned);
}

TEST(Expander, RevisionChangesOnlyMovedRoles)
{
  // 回歸（itest G6）：入侵者移動 8 m → front、rear 改版；observer（retarget false）不改。
  // 空中（追蹤）2026-12-02 起 retarget true（M3 第 4 項：監視器的位置要送到無人機）→ 也改版。
  // 小位移（1 m）不重新拍賣
  Incident inc = incident("perimeter_intrusion", -20.0, 8.0);
  const Plan before = swarm_events::expand(inc, fx().rules, fx().registry, fx().site);
  inc.x += 8.0;
  inc.revision = 1;
  const Plan moved = swarm_events::expand(inc, fx().rules, fx().registry, fx().site);
  ASSERT_TRUE(before.ok && moved.ok);
  EXPECT_EQ(swarm_events::changedRoles(before, moved), (std::vector<std::string>{"aerial_overwatch", "front", "rear"}));
  inc.x = -19.0;
  const Plan small = swarm_events::expand(inc, fx().rules, fx().registry, fx().site);
  EXPECT_TRUE(swarm_events::changedRoles(before, small).empty());
}

TEST(Expander, FixedPointRolesFollowTheTarget)
{
  // 2026-12-09（itest m3_two_persons：rear 狗拍的是派遣時的位置，入侵者早就走了）：front／rear 站在區域的固定觀察點
  // （Z_HV_A 的 poi，任務點不動），入侵者走了 5 m → 看的目標變了，照樣改版；走 1 m 不改；observer（retarget false）不改
  Incident inc = incident("perimeter_intrusion", -18.0, 17.5);
  const Plan before = swarm_events::expand(inc, fx().rules, fx().registry, fx().site);
  inc.x += 5.0;
  inc.revision = 1;
  const Plan moved = swarm_events::expand(inc, fx().rules, fx().registry, fx().site);
  ASSERT_TRUE(before.ok && moved.ok);
  EXPECT_DOUBLE_EQ(role(before, "front").x, role(moved, "front").x);   // 觀察點沒動
  EXPECT_EQ(swarm_events::changedRoles(before, moved), (std::vector<std::string>{"aerial_overwatch", "front", "rear"}));
  inc.x = -17.0;
  const Plan small = swarm_events::expand(inc, fx().rules, fx().registry, fx().site);
  EXPECT_TRUE(swarm_events::changedRoles(before, small).empty());
}

TEST(Expander, UnknownTypeAndRule)
{
  EXPECT_EQ(swarm_events::expand(incident("no_such_event", 0, 0), fx().rules, fx().registry, fx().site).code,
    "UNKNOWN_EVENT_TYPE");
  ExpandOptions opt;
  opt.rule = "no_such_rule";
  EXPECT_EQ(swarm_events::expand(incident("fire", 0, 0), fx().rules, fx().registry, fx().site, opt).code,
    "UNKNOWN_RULE");
}

TEST(Expander, PlanJsonParses)
{
  // 整組的 JSON（給日誌、控制中心）可以解析，角色數一樣
  const Plan plan = swarm_events::expand(incident("perimeter_intrusion", -20.0, 8.0), fx().rules, fx().registry,
      fx().site);
  ASSERT_TRUE(plan.ok);
  const auto doc = YAML::Load(plan.json);
  EXPECT_EQ(doc["roles"].size(), 4u);
  EXPECT_EQ(doc["rule"].as<std::string>(), "perimeter_intrusion");
  EXPECT_EQ(doc["coupling"]["distinct_agent_set"].as<int>(), 6);
}

TEST(Expander, ZonePatrolUsesIncidentZone)
{
  // 告警風暴的區域巡查（C 批）：{incident.zone} 代換成事件所在區域；位置是區域中心；不限平台（高壓區狗不能進，不做 preflight）
  Incident inc = incident("fire", -10.0, 0.5);   // Z_HV_B
  ExpandOptions opt;
  opt.rule = "zone_patrol";
  const Plan plan = swarm_events::expand(inc, fx().rules, fx().registry, fx().site, opt);
  ASSERT_TRUE(plan.ok) << plan.code << " " << plan.reason;
  ASSERT_EQ(plan.roles.size(), 1u);
  const PlannedRole & r = role(plan, "area_patroller");
  EXPECT_EQ(r.location_source, "zone:Z_HV_B");
  EXPECT_EQ(r.priority, 1);
  EXPECT_EQ(r.platform_code, 0);
  EXPECT_NEAR(r.y, 0.0, 0.5);
  EXPECT_EQ(steps(r)[1]["params"]["area"].as<std::string>(), "Z_HV_B");
}

TEST(Expander, InspectLooksAtTheTargetNotTheStandPoint)
{
  // 2026-11-25（l5_l6_plan.md 4.6 第 8 點）：展開器給 go_to.location（觀察點）、standoff_m 與 inspect.location（看的目標）；
  // 最終站點由 BT 用載具的實際位置算。觀察點偏離事件（前後包夾 ±3 m）時，inspect 看的仍是事件位置
  const Plan plan = swarm_events::expand(incident("perimeter_intrusion", -20.0, 8.0), fx().rules, fx().registry,
      fx().site);
  ASSERT_TRUE(plan.ok) << plan.code << " " << plan.reason;
  const auto fs = steps(role(plan, "front"));
  EXPECT_DOUBLE_EQ(fs[0]["location"]["x"].as<double>(), -17.0);   // 站：觀察點
  EXPECT_DOUBLE_EQ(fs[1]["location"]["x"].as<double>(), -20.0);   // 看：事件
  EXPECT_DOUBLE_EQ(fs[1]["location"]["y"].as<double>(), 8.0);
  // 火警（2026-11-28）：站位由展開器算好——go_to.location 是離火 2.5 m、禁狗區外的點，standoff_m 拿掉；inspect 看火
  const Plan fire = swarm_events::expand(incident("fire", 20.0, -25.0), fx().rules, fx().registry, fx().site);
  ASSERT_TRUE(fire.ok) << fire.reason;
  const auto gs = steps(role(fire, "ground_fire_verify"));
  EXPECT_FALSE(gs[0]["params"] && gs[0]["params"]["standoff_m"]);
  EXPECT_NEAR(std::hypot(gs[0]["location"]["x"].as<double>() - 20.0, gs[0]["location"]["y"].as<double>() + 25.0), 2.5, 0.05);
  EXPECT_DOUBLE_EQ(gs[1]["location"]["x"].as<double>(), 20.0);
  // 設備：站在設備的觀察姿態，看的是設備本身
  Incident hot = incident("thermal_anomaly", 0.0, 0.0);
  hot.asset = "machine:TA2";
  const Plan th = swarm_events::expand(hot, fx().rules, fx().registry, fx().site);
  ASSERT_FALSE(th.roles.empty());   // yard 的機隊沒有熱像儀（FLEET_INFEASIBLE），角色的 spec 照樣組好
  const auto * dev = fx().site.device("machine:TA2");
  ASSERT_NE(dev, nullptr);
  const auto ts = steps(th.roles[0]);
  EXPECT_DOUBLE_EQ(ts[1]["location"]["x"].as<double>(), dev->x);
  EXPECT_DOUBLE_EQ(ts[1]["location"]["y"].as<double>(), dev->y);
}

TEST(Expander, StandPointStaysOutOfNoDogZones)
{
  // 2026-11-28（itest demo：F_T2 在中間的高壓區 Z_HV_B 裡，狗 BT 依自己過來的方向往後退 2.5 m，退回禁區）：
  // 火在禁狗區裡 → 狗的站位離火 ≥ 2.5 m、在禁狗區外、離邊線 ≥ kZoneClearance（0.8 m）；任務位置（出價用）照舊是禁區外的觀察點。
  // 2026-12-08 起禁狗區是 Z_NODOG_TB34（x −13.5～3.5、y −3～3）：靠東邊線、中間、靠西邊線各一個
  for (const auto & xy : {std::array<double, 2>{{2.9, 0.8}}, std::array<double, 2>{{-5.2, -0.5}},
      std::array<double, 2>{{-12.0, 2.0}}})
  {
    const Plan plan = swarm_events::expand(incident("fire", xy[0], xy[1]), fx().rules, fx().registry, fx().site);
    ASSERT_TRUE(plan.ok) << plan.reason;
    const auto & g = role(plan, "ground_fire_verify");
    const auto st = steps(g);
    const double sx = st[0]["location"]["x"].as<double>(), sy = st[0]["location"]["y"].as<double>();
    EXPECT_GE(std::hypot(sx - xy[0], sy - xy[1]), 2.5 - 0.05);
    EXPECT_TRUE(swarm_events::forbiddenZone(fx().site, "quadruped", sx, sy).empty()) << sx << ", " << sy;
    for (int k = 0; k < 8; ++k) {
      const double a = 3.14159265358979 * k / 4.0;
      // 2026-11-30：離邊線至少 kZoneClearance（0.8 m：機身半徑 0.45＋裕度，Nav2 禁區層有膨脹）
      const double c = swarm_events::kZoneClearance - 0.05;
      EXPECT_TRUE(swarm_events::forbiddenZone(fx().site, "quadruped", sx + c * std::cos(a), sy + c * std::sin(a)).empty());
    }
    EXPECT_TRUE(swarm_events::forbiddenZone(fx().site, "quadruped", g.x, g.y).empty());
    EXPECT_NE(g.location_source.find("stand"), std::string::npos) << g.location_source;
    EXPECT_DOUBLE_EQ(st[1]["location"]["x"].as<double>(), xy[0]);   // inspect 看的是火本身
  }
}

TEST(Expander, BoyuRulesAreOneDogEach)
{
  // site-config/yard/event_rules_boyu.yaml（照伯宇 event_bridge 的規則，2026-11-25）：每個事件都是 1 隻狗、沒有空中角色；
  // 展開都通過 TaskSpec 檢查與機隊可行性；火、煙、確認的 go_to 站開 2.5 m；入侵是 track → speak → 通知值班
  const auto rules = swarm_events::loadEventRules(std::string(SITE_DIR) + "/event_rules_boyu.yaml");
  struct Case
  {
    const char * type;
    double x, y;
    const char * rule;   // 空 = 預設範本
  };
  const Case cases[] = {
    {"perimeter_intrusion", -10.0, 15.0, ""}, {"fire", 20.0, -25.0, ""}, {"smoke", 20.0, -25.0, ""},
    {"thermal_anomaly", -10.0, 15.0, ""}, {"left_object", 0.0, -25.0, ""}, {"fire", 0.0, -25.0, "single_dog_verify"},
    {"fire", 0.0, -25.0, "zone_patrol"}};
  for (const Case & c : cases) {
    ExpandOptions opt;
    opt.rule = c.rule;
    const Plan plan = swarm_events::expand(incident(c.type, c.x, c.y), rules, fx().registry, fx().site, opt);
    ASSERT_TRUE(plan.ok) << c.type << " " << c.rule << "：" << plan.code << " " << plan.reason;
    ASSERT_EQ(plan.roles.size(), 1u) << c.type;
    const auto st = steps(plan.roles[0]);
    if (std::string(c.rule) != "zone_patrol") {
      EXPECT_EQ(plan.roles[0].platform_code, 2) << c.type;   // quadruped
    }
    if (std::string(c.type) == "perimeter_intrusion") {
      ASSERT_EQ(st.size(), 4u);
      EXPECT_EQ(st[1]["action"].as<std::string>(), "track");
      EXPECT_EQ(st[1]["params"]["duration_s"].as<int>(), 30);
      EXPECT_EQ(st[2]["params"]["template"].as<std::string>(), "intrusion_warning");
      EXPECT_EQ(st[3]["params"]["severity"].as<std::string>(), "critical");
    } else if (std::string(c.rule) != "zone_patrol") {
      // 站開 2.5 m 由展開器算進 go_to.location（2026-11-28），不在禁狗區
      EXPECT_FALSE(st[0]["params"] && st[0]["params"]["standoff_m"]) << c.type;
      const double sx = st[0]["location"]["x"].as<double>(), sy = st[0]["location"]["y"].as<double>();
      EXPECT_GE(std::hypot(sx - c.x, sy - c.y), 2.5 - 0.05) << c.type;
      EXPECT_TRUE(swarm_events::forbiddenZone(fx().site, "quadruped", sx, sy).empty()) << c.type;
    }
  }
}

TEST(Expander, ZoneClearanceIsConfigurable)
{
  // 站位離禁區邊線的距離可以設（2026-11-30，原本寫死 0.5 m）：0.8 m（預設）比 0.5 m 離邊線遠
  const std::array<double, 2> fire{{-5.0, 0.0}};   // 禁狗區 Z_NODOG_TB34 裡
  auto edge = [](const Plan & plan) {
      const auto st = steps(role(plan, "ground_fire_verify"));
      const double sx = st[0]["location"]["x"].as<double>(), sy = st[0]["location"]["y"].as<double>();
      double d = 0.0;   // 往外多少還在禁區外（每 0.05 m 試 8 個方向）
      for (double r = 0.0; r < 3.0; r += 0.05) {
        bool ok = true;
        for (int k = 0; k < 8 && ok; ++k) {
          const double a = 3.14159265358979 * k / 4.0;
          ok = swarm_events::forbiddenZone(fx().site, "quadruped", sx + r * std::cos(a), sy + r * std::sin(a)).empty();
        }
        if (!ok) {
          break;
        }
        d = r;
      }
      return d;
    };
  ExpandOptions near, far;
  near.zone_clearance_m = 0.5;
  far.zone_clearance_m = 0.8;
  const Plan a = swarm_events::expand(incident("fire", fire[0], fire[1]), fx().rules, fx().registry, fx().site, near);
  const Plan b = swarm_events::expand(incident("fire", fire[0], fire[1]), fx().rules, fx().registry, fx().site, far);
  ASSERT_TRUE(a.ok && b.ok);
  EXPECT_GE(edge(a), 0.5 - 0.05);
  EXPECT_GE(edge(b), 0.8 - 0.05);
}

TEST(Expander, StationsKeepApartFromOtherIncidents)
{
  // 2026-12-07（任務點不同但很近 → 兩台在相鄰的目標間反覆避讓、晃動）：別的事件還開著的角色站位（occupied），
  // 同平台的站位要隔 2 m —— Planner 挪開（2-1 驗收情境 8 的做法）；不同平台不互相影響
  const Incident inc = incident("perimeter_intrusion", -20.0, 8.0);
  ExpandOptions opt;
  opt.occupied.push_back(swarm_events::Station{"quadruped", -17.0, 8.0, "ev_9 front", 77, 0});
  const Plan plan = swarm_events::expand(inc, fx().rules, fx().registry, fx().site, opt);
  ASSERT_TRUE(plan.ok) << plan.code << " " << plan.reason;
  const auto & front = role(plan, "front");
  EXPECT_GE(std::hypot(front.station_x + 17.0, front.station_y - 8.0), 1.99);   // 座標取到 0.01 m
  EXPECT_LE(std::hypot(front.station_x + 17.0, front.station_y - 8.0), 2.51);   // 由近往遠、每圈 0.5 m
  EXPECT_TRUE(front.blocked_by.empty());
  EXPECT_NE(front.location_source.find("spaced"), std::string::npos) << front.location_source;
  // 無人機在同一點：狗的站位不用挪
  ExpandOptions uav;
  uav.occupied.push_back(swarm_events::Station{"uav", -17.0, 8.0, "ev_9 air", 78, 0});
  const Plan p2 = swarm_events::expand(inc, fx().rules, fx().registry, fx().site, uav);
  ASSERT_TRUE(p2.ok);
  EXPECT_DOUBLE_EQ(role(p2, "front").station_x, -17.0);
  EXPECT_TRUE(role(p2, "front").blocked_by.empty());
}

TEST(Expander, StationBlockedWhenNoRoomToMove)
{
  // 挪 5 m 內都找不到離別的站位 2 m 的點 → 照原本的站位，標記擋住它的任務（event_manager 依優先級排先後）
  const Incident inc = incident("perimeter_intrusion", -20.0, 8.0);
  ExpandOptions opt;
  for (double dx = -8.0; dx <= 8.0; dx += 1.5) {
    for (double dy = -8.0; dy <= 8.0; dy += 1.5) {
      opt.occupied.push_back(swarm_events::Station{"quadruped", -17.0 + dx, 8.0 + dy, "ev_9 grid", 99, 2});
    }
  }
  const Plan plan = swarm_events::expand(inc, fx().rules, fx().registry, fx().site, opt);
  ASSERT_TRUE(plan.ok) << plan.code << " " << plan.reason;
  const auto & front = role(plan, "front");
  EXPECT_DOUBLE_EQ(front.station_x, -17.0);
  EXPECT_EQ(front.blocked_by, "ev_9 grid");
  EXPECT_EQ(front.blocked_task, 99u);
  EXPECT_EQ(front.blocked_priority, 2);
  // 間距 0 = 不檢查
  opt.station_separation_m = 0.0;
  const Plan off = swarm_events::expand(inc, fx().rules, fx().registry, fx().site, opt);
  ASSERT_TRUE(off.ok);
  EXPECT_TRUE(role(off, "front").blocked_by.empty());
}

TEST(Expander, StandPointAvoidsWalls)
{
  // 2026-12-14（8F 室內）：場域有牆（map.yaml）時，站開點不能在牆上、也不能隔著牆（8F 火警的站開點原本挑到牆後，狗到不了）。
  // 火在 (20, −25)，正下方 1 m 有一道東西向的牆（x 10～30、厚 0.2 m）：站位要在牆的北邊、看得到火
  swarm_cbba::Site site = fx().site;
  auto & w = site.walls;
  w.width = 1000;
  w.height = 1000;
  w.resolution = 0.1;
  w.origin_x = -50.0;
  w.origin_y = -50.0;
  w.occupied.assign(static_cast<std::size_t>(w.width) * w.height, 0);
  for (double x = 10.0; x <= 30.0; x += 0.05) {
    for (double y = -26.2; y <= -26.0; y += 0.05) {
      const int c = static_cast<int>(std::floor((x - w.origin_x) / w.resolution));
      const int r = w.height - 1 - static_cast<int>(std::floor((y - w.origin_y) / w.resolution));
      w.occupied[static_cast<std::size_t>(r) * w.width + c] = 1;
    }
  }
  const Plan plan = swarm_events::expand(incident("fire", 20.0, -25.0), fx().rules, fx().registry, site);
  ASSERT_TRUE(plan.ok) << plan.code << " " << plan.reason;
  const auto & gnd = role(plan, "ground_fire_verify");
  EXPECT_GT(gnd.station_y, -26.0) << "站位 (" << gnd.station_x << ", " << gnd.station_y << ") 在牆後";
  EXPECT_FALSE(site.walls.wallBetween(20.0, -25.0, gnd.station_x, gnd.station_y));
  EXPECT_FALSE(site.walls.wallNear(gnd.station_x, gnd.station_y, 0.8));
  EXPECT_GE(std::hypot(gnd.station_x - 20.0, gnd.station_y + 25.0), 2.5 - 1e-6);
}
