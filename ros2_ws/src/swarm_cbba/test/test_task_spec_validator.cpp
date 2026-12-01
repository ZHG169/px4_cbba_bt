// 整組 TaskSpec 的九層檢查器（PLN-2，M2，2026-12-01；registry/api.md 第 2、4 節）：用 repo 的 registry/ 與 site-config/yard
#include <gtest/gtest.h>

#include <string>

#include "swarm_cbba/registry.hpp"
#include "swarm_cbba/task_spec_validator.hpp"

using namespace swarm_cbba;

namespace
{
const Registry & reg()
{
  static const Registry r = loadRegistry(REGISTRY_DIR);
  return r;
}
const Site & site()
{
  static const Site s = loadSite(SITE_DIR);
  return s;
}

GroupValidation check(const std::string & spec, const GroupValidateOptions & o = GroupValidateOptions{})
{
  return validateTaskSpec(spec, reg(), &site(), fleetFromRegistry(reg(), &site()), o);
}

bool hasCode(const std::vector<SpecIssue> & issues, const std::string & code)
{
  for (const auto & i : issues) {
    if (i.code == code) {
      return true;
    }
  }
  return false;
}

std::string dump(const GroupValidation & v)
{
  return v.toJson();
}

// api.md 第 4 節的入侵範例（站位改成 yard 的觀察點；追人保持 3 m = person 的 UAV 安全距離）
std::string intrusion(const std::string & extra_role = "", const std::string & precedence = "aerial_overwatch")
{
  return R"({"schema_version": "1.1", "priority": "P0", "expires_s": 600,
    "incident": {"event_id": "ev_1", "event_type": "perimeter_intrusion", "revision": 1,
                 "location": {"x": -10.0, "y": 15.0}, "track_id": "trk_88"},
    "roles": [
      {"role": "aerial_overwatch", "platform": "uav", "required_capabilities": ["mobility_air", "rgb_camera"],
       "optional": true,
       "steps": [{"action": "go_to", "location": {"poi": "OBS_HV_A_AIR"}},
                 {"action": "track", "object": "person:trk_88", "params": {"distance_m": 3.0, "duration_s": 30}},
                 {"action": "return_to_dock"}]},
      {"role": "front", "platform": "quadruped", "required_capabilities": ["mobility_ground", "rgb_camera", "speaker"],
       "steps": [{"action": "go_to", "location": {"poi": "OBS_HV_A_FRONT"}},
                 {"action": "inspect", "object": "person", "params": {"mode": "rgb", "duration_s": 5}},
                 {"action": "speak", "params": {"template": "intrusion_warning"}}]},
      {"role": "rear", "platform": "quadruped", "required_capabilities": ["mobility_ground", "rgb_camera"],
       "steps": [{"action": "go_to", "location": {"poi": "OBS_HV_A_REAR"}},
                 {"action": "inspect", "object": "person"}]})" + extra_role + R"(],
    "coupling": {"precedence": [[")" + precedence + R"(", "front"]], "sync_window_s": 15},
    "fallback_template": "single_dog_verify"})";
}
}  // namespace

TEST(TaskSpecValidator, IntrusionExamplePasses)
{
  // 九層都過；speak 的狗實作還沒做 → 只警告（和閘道一樣，由各台能做的動作決定）；實作都還沒 field_verified → 要核准
  const auto v = check(intrusion());
  EXPECT_TRUE(v.ok()) << dump(v);
  EXPECT_EQ(v.layers.size(), 9u);
  EXPECT_TRUE(v.requires_approval);
  EXPECT_FALSE(v.use_fallback);
  EXPECT_TRUE(hasCode(v.warnings, "AUTONOMY_NOT_VERIFIED"));
  EXPECT_TRUE(hasCode(v.warnings, "PLATFORM_NOT_SUPPORTED"));
  EXPECT_FALSE(hasCode(v.warnings, "UAV_NOT_LANDED_AT_END"));   // 有 return_to_dock
  const std::string json = v.toJson();
  EXPECT_EQ(json.rfind("{\"schema_version\":\"1.0\",\"ok\":true", 0), 0u) << json;
}

TEST(TaskSpecValidator, RoleIssuesCarryRolePath)
{
  // 角色裡的錯誤（params 層）路徑帶 roles[i]，積木編輯器標在出錯的積木上
  std::string spec = intrusion();
  spec.replace(spec.find("\"duration_s\": 5"), 15, "\"duration_s\": 90");
  const auto v = check(spec);
  ASSERT_FALSE(v.ok());
  EXPECT_EQ(v.errors.front().layer, "params");
  EXPECT_EQ(v.errors.front().code, "PARAM_OUT_OF_RANGE");
  EXPECT_EQ(v.errors.front().path, "roles[1].steps[1].params.duration_s");
  bool params_bad = false;
  for (const auto & l : v.layers) {
    params_bad = params_bad || (l.layer == "params" && !l.ok);
  }
  EXPECT_TRUE(params_bad);
}

TEST(TaskSpecValidator, FormatAndVocabulary)
{
  // 形狀：沒有 priority、precedence 的角色不在、角色名稱重複；詞彙：不認得的平台、能力
  EXPECT_TRUE(hasCode(check(R"({"schema_version": "1.0", "roles": [{"role": "a", "platform": "uav",
    "steps": [{"action": "go_to", "location": {"x": 0, "y": 8}}]}]})").errors, "SCHEMA"));
  EXPECT_TRUE(hasCode(check(intrusion("", "ghost")).errors, "BAD_COUPLING"));
  EXPECT_TRUE(hasCode(check(intrusion(R"(, {"role": "rear", "platform": "quadruped",
    "steps": [{"action": "go_to", "location": {"poi": "OBS_HV_A_REAR"}}]})")).errors, "SCHEMA"));
  EXPECT_TRUE(hasCode(check(intrusion(R"(, {"role": "boat", "platform": "usv",
    "steps": [{"action": "go_to", "location": {"x": 0, "y": 8}}]})")).errors, "UNKNOWN_PLATFORM"));
  EXPECT_TRUE(hasCode(check(intrusion(R"(, {"role": "sniffer", "platform": "quadruped",
    "required_capabilities": ["nose"], "steps": [{"action": "go_to", "location": {"x": 0, "y": 8}}]})")).errors,
    "UNKNOWN_CAPABILITY"));
  // 不認得的欄位只警告
  const auto extra = check(intrusion(R"(, {"role": "extra", "platform": "quadruped", "colour": "red",
    "steps": [{"action": "go_to", "location": {"x": 0, "y": 8}}]})"));
  EXPECT_TRUE(extra.ok()) << dump(extra);
  EXPECT_TRUE(hasCode(extra.warnings, "SCHEMA_UNKNOWN_KEY"));
}

TEST(TaskSpecValidator, FleetFeasibilityAndFallback)
{
  // 機隊（fleet_state）只有沒喇叭的狗：front 沒人能做 → ROLE_NO_ROBOT、use_fallback；aerial（optional）沒有無人機 → 警告
  const std::string req = R"({"task_spec": )" + intrusion() + R"(,
    "fleet_state": [{"id": 50, "available_capabilities": ["mobility_ground", "rgb_camera"], "battery": 0.9},
                    {"id": 51, "available_capabilities": ["mobility_ground", "rgb_camera"]}]})";
  const std::string json = handleValidateRequest(req, reg(), &site());
  EXPECT_EQ(json.rfind("{\"schema_version\":\"1.0\",\"ok\":false,\"requires_approval\":true,\"use_fallback\":true", 0),
    0u) << json;
  EXPECT_NE(json.find("\"ROLE_NO_ROBOT\",\"path\":\"roles[1]\""), std::string::npos) << json;
  EXPECT_NE(json.find("OPTIONAL_ROLE_NO_ROBOT"), std::string::npos) << json;
  // 有喇叭（fleet.yaml 宣告的）就可以
  const std::string ok_req = R"({"task_spec": )" + intrusion() + R"(, "fleet_state": [{"id": 50}, {"id": 1}]})";
  const std::string ok_json = handleValidateRequest(ok_req, reg(), &site());
  EXPECT_EQ(ok_json.rfind("{\"schema_version\":\"1.0\",\"ok\":true", 0), 0u) << ok_json;
}

TEST(TaskSpecValidator, Endurance)
{
  // UAV 0.5 m/s、續航 900 s：從 PAD 到 OBS_HV_A_AIR 約 54 m，來回＋追 30 s ≈ 250 s；電量 0.2（180 s）不夠 →
  // 必要角色是錯誤、optional 是警告
  const std::string uav_role = R"({"schema_version": "1.0", "priority": "P1", "roles": [
      {"role": "watch", "platform": "uav", "optional": OPT,
       "steps": [{"action": "go_to", "location": {"poi": "OBS_HV_A_AIR"}},
                 {"action": "track", "object": "person", "params": {"distance_m": 3.0, "duration_s": 30}}]}]})";
  const auto req = [&](const std::string & optional, double battery) {
      std::string spec = uav_role;
      spec.replace(spec.find("OPT"), 3, optional);
      return R"({"task_spec": )" + spec + R"(, "fleet_state": [{"id": 1, "battery": )" + std::to_string(battery) +
             "}]}";
    };
  const std::string low = handleValidateRequest(req("false", 0.2), reg(), &site());
  EXPECT_NE(low.find("\"layer\":\"endurance\",\"code\":\"ENDURANCE_EXCEEDED\""), std::string::npos) << low;
  EXPECT_EQ(low.rfind("{\"schema_version\":\"1.0\",\"ok\":false", 0), 0u) << low;
  const std::string optional = handleValidateRequest(req("true", 0.2), reg(), &site());
  EXPECT_EQ(optional.rfind("{\"schema_version\":\"1.0\",\"ok\":true", 0), 0u) << optional;
  EXPECT_NE(optional.find("ENDURANCE_EXCEEDED"), std::string::npos) << optional;
  const std::string full = handleValidateRequest(req("false", 1.0), reg(), &site());
  EXPECT_EQ(full.find("ENDURANCE_EXCEEDED"), std::string::npos) << full;
}

TEST(TaskSpecValidator, ScaleAndLayerSelection)
{
  // 角色數上限 8；options.layers 只回報要的層
  std::string roles;
  for (int i = 0; i < 9; ++i) {
    roles += std::string(i ? "," : "") + R"({"role": "r)" + std::to_string(i) +
      R"(", "platform": "quadruped", "steps": [{"action": "go_to", "location": {"x": 0, "y": 8}}]})";
  }
  const std::string spec = R"({"schema_version": "1.0", "priority": "P2", "roles": [)" + roles + "]}";
  EXPECT_TRUE(hasCode(check(spec).errors, "TOO_MANY_ROLES"));
  GroupValidateOptions only;
  only.layers = {"format", "fleet"};
  const auto v = check(spec, only);
  EXPECT_EQ(v.layers.size(), 2u);
  EXPECT_TRUE(v.ok()) << dump(v);   // scale 的錯誤不回報
}

TEST(TaskSpecValidator, ExpanderPlanJsonAndBadRequests)
{
  // 展開器 plan_json 的角色是 role.spec.steps、帶 position：照收；請求不對 → BAD_REQUEST
  const std::string plan = R"({"schema_version": "1.0", "event_id": "ev_9", "priority": "P2", "roles": [
      {"role": "inspector", "platform": "any", "required_capabilities": ["rgb_camera"], "optional": false,
       "position": {"x": 0.0, "y": 8.0}, "location_source": "incident", "precedence": 0,
       "spec": {"template": "inspection_point", "role": "inspector",
                "steps": [{"action": "go_to", "location": {"x": 0.0, "y": 8.0}},
                          {"action": "inspect", "params": {"duration_s": 5}}]}}]})";
  const auto v = check(plan);
  EXPECT_TRUE(v.ok()) << dump(v);
  for (const char * bad : {"[1]", "{\"fleet_state\": []}", "{\"task_spec\": {}, \"options\": {\"layers\": [\"x\"]}}",
      "{\"roles\": [], \"fleet_state\": [{\"id\": 99}]}", "{"})
  {
    const std::string json = handleValidateRequest(bad, reg(), &site());
    EXPECT_NE(json.find("BAD_REQUEST"), std::string::npos) << bad << " → " << json;
  }
}
