// 整組 TaskSpec 的九層檢查器（PLN-2，M2，2026-12-01；registry/api.md 第 2 節 /validate、第 4 節 TaskSpec）
//
// 輸入是規劃器（範本展開、VLM 提案、積木編輯器）的一整組角色；每個角色的 steps 交給 spec_validator（format、vocabulary、
// params、preconditions、zones，PLN-2 的層全開），這裡另外做整組的：
//   format      最上層與角色的形狀（task_spec.schema.json：schema_version、priority、roles、role、platform…）；
//               不認得的鍵只警告（之後的版本可能會加）；coupling.precedence 的角色名稱要在
//   vocabulary  角色的 platform（any 或 platforms.yaml）、required_capabilities（tools.yaml）
//   fleet       每個角色至少一台機隊的載具：平台、能力（fleet_state 的可用能力，沒給用 fleet.yaml）、能做的動作
//               （supportedActions）都符合；非 optional 沒有 → ROLE_NO_ROBOT（錯誤）＋ use_fallback；optional → 警告
//   endurance   有續航模型的平台（platforms.yaml 的 endurance_s、cruise_speed）：每台能做的載具從目前位置（沒給用起降板、
//               充電樁）到角色的位置、再回起點，加上作業時間（steps 的 duration_s 加總），都超過「續航 × 電量」→
//               ENDURANCE_EXCEEDED（非 optional 錯誤、optional 警告）。不知道位置、起點的載具不判
//   risk        risk: high 的動作 → HIGH_RISK；實作還沒 field_verified → AUTONOMY_NOT_VERIFIED；都是警告，
//               有就 requires_approval（TaskSpec 自己寫 requires_approval: true 也是）
//   scale       角色數 ≤ max_roles（8）；每角色的步數在 spec_validator（20）
// 不依賴 ROS；/gcs/validate（swarm_events 的 event_manager）與 validate_task_spec 指令都用這裡。
#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "cbba_core/types.hpp"
#include "swarm_cbba/registry.hpp"
#include "swarm_cbba/spec_validator.hpp"

namespace swarm_cbba
{

constexpr std::size_t kMaxRoles = 8;   // api.md 的 scale 層：每組 8 個角色

// 九層的順序（api.md 第 2 節）
const std::vector<std::string> & validationLayers();

// 機隊目前的狀態（/validate 的 fleet_state；沒給時由 fleet.yaml 產生：宣告的能力、滿電、在起點）
struct FleetMember
{
  cbba_core::AgentId id{cbba_core::kNoAgent};
  std::string name;
  std::string platform;                        // platforms.yaml 的 name
  std::vector<std::string> capabilities;       // 目前可用的（扣掉故障的）
  double battery{1.0};                         // 0～1
  bool airborne{false};
  std::optional<std::array<double, 2>> position;   // 目前位置（map ENU）；沒有 = 在起點
  std::optional<std::array<double, 2>> home;       // 起降板／充電樁（fleet.yaml 的 landing_pads、docks）
};

// fleet.yaml 的全部載具（閘道不算）；site 給的話填起點
std::vector<FleetMember> fleetFromRegistry(const Registry & registry, const Site * site);

// 能做這個角色的載具：平台（any = 都可以）、能力、steps 用到的動作都能做
std::vector<const FleetMember *> capableMembers(const Registry & registry, const std::vector<FleetMember> & fleet,
  const std::string & platform, const std::vector<std::string> & capabilities,
  const std::vector<std::string> & actions);

// 續航：known = 至少一台有續航模型而且知道起點；ok = 其中至少一台來得及回來（沒有 known 的也算 ok）
struct EnduranceResult
{
  bool known{false};
  bool ok{true};
};
EnduranceResult enduranceCheck(const Registry & registry, const std::vector<const FleetMember *> & members,
  double x, double y, double service_time_s);

struct LayerResult
{
  std::string layer;
  bool ok{true};
};

struct GroupValidation
{
  std::vector<LayerResult> layers;     // 只列要求的層（options.layers）
  std::vector<SpecIssue> errors;
  std::vector<SpecIssue> warnings;
  bool requires_approval{false};
  bool use_fallback{false};
  bool ok() const {return errors.empty();}
  std::string toJson() const;          // api.md 第 2 節的回應
};

struct GroupValidateOptions
{
  std::set<std::string> layers;        // 空 = 全部；其他層照樣檢查，只是不回報
  bool uav_must_land_at_end{false};    // 見 ValidateOptions
  std::size_t max_roles{kMaxRoles};
};

// task_spec：api.md 第 4 節的 JSON（角色的 steps 寫在 role.steps，或展開器 plan_json 的 role.spec.steps）
GroupValidation validateTaskSpec(const std::string & task_spec, const Registry & registry, const Site * site,
  const std::vector<FleetMember> & fleet, const GroupValidateOptions & options = GroupValidateOptions{});

// /validate 的請求 → 回應（都是 JSON）：{"task_spec": {...}, "fleet_state": [...], "options": {"layers": [...]}}；
// 沒有 task_spec 但有 roles 時把整份當成 task_spec。請求本身不對 → 回應 ok false、format 層的 BAD_REQUEST
std::string handleValidateRequest(const std::string & request, const Registry & registry, const Site * site,
  const GroupValidateOptions & defaults = GroupValidateOptions{});

}  // namespace swarm_cbba
