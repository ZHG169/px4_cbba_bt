// 範本展開器（L6 任務生成 PLN-1，2026-11-23；docs/l5_l6_plan.md 第 3 節）
//
// 一個事件（Incident：類型、位置、區域、track_id、設備）＋一條規則 → 一組角色（Plan）：每個角色的 CBBA 任務欄位
// （平台、能力、優先級、位置、optional、precedence、distinct、all-or-nothing、sync_window）和它的 TaskSpec（JSON）。
// 只做規劃，不注入：注入由呼叫的人做（/gcs/expand_incident 只回傳 Plan；使用者 2026-11-23）。
//
// 展開的步驟：
//   1 位置：location（incident＋offset、poi、asset、zone、dock）；poi 依事件所在區域、平台挑，多個取最近，沒有就用 incident＋offset
//   2 preflight（2-1 第三節「目標點不可達 → 移到最近的可達觀察點」）：限平台的角色的觀察點落在這個平台的禁入區
//     → 移到最近的可達點；不限平台（any）的照原位置（能不能進由各台的出價決定，使用者 2026-11-22）
//   3 steps：代換 {incident.*}、wait_for 的角色名稱 → role_index、沒寫 location 的 go_to 填觀察點座標
//   4 檢查：TaskSpec（spec_validator：格式、詞彙、參數、位置、步數、平台、條件；2026-12-01 起也做前置條件鏈、禁入區、
//     安全距離、天花板）；機隊可行性、續航和 /gcs/validate 共用 swarm_cbba/task_spec_validator：
//       機隊可行性：非 optional 角色要有載具（fleet.yaml，或呼叫的人給的可用清單）平台、能力、能做的動作都符合 → 否則 FLEET_INFEASIBLE
//       續航：每個可行的載具從自己的起降板／充電樁到觀察點來回＋作業時間都超過平台的續航 → 只警告 ENDURANCE
// 不依賴 ROS。
#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "cbba_core/types.hpp"
#include "swarm_cbba/registry.hpp"
#include "swarm_events/event_rules.hpp"

namespace swarm_events
{

// 事件（L5 的輸出；registry/api.md 第 6 節的 Event 中，展開需要的部分）
struct Incident
{
  std::string event_id;
  std::string event_type;         // event_types.yaml 的名稱
  std::uint16_t revision{0};      // incident revision（UAV 定位、位置更新後 + 1）
  double x{0.0}, y{0.0}, z{0.0};  // map ENU
  double radius_m{0.0};
  std::string zone;               // 空 = 由位置判斷（包含它的區域裡面積最小的）
  std::string track_id;
  std::string asset;              // 設備 id（類別:實例；熱異常等 locate: asset 的事件）
};

struct PlannedRole
{
  std::string role;
  std::uint8_t role_index{0};
  std::uint8_t role_count{0};
  std::string platform;           // uav、quadruped、any
  std::uint8_t platform_code{0};  // 0 ANY、1 uav、2 quadruped（platforms.yaml 的 code）
  std::vector<std::string> required_capabilities;
  std::uint8_t priority{3};       // P0～P3
  double x{0.0}, y{0.0}, z{0.0};
  std::string location_source;    // incident、poi:OBS_HV_A_FRONT、asset:machine:TA1、zone:Z、dock:D、
                                  // 以及 preflight 移過的「… → anchor (x, y) out of Z_HV_B」
  bool optional{false};
  bool skip_satisfies{false};
  bool all_or_nothing{false};
  std::uint8_t precedence{0};     // 要等的角色（位元 = role_index）
  std::uint8_t distinct_agent_set{0};
  std::uint16_t sync_window_s{0};
  std::string fallback_template;
  bool requires_approval{false};
  double expires_s{0.0};
  double value{100.0};
  double service_time_s{30.0};
  double commit_radius_m{0.0};    // 規則的 commit_radius_m（2026-12-11）
  int preempt_margin_pct{0};      // 規則的 preempt_margin_pct
  bool retarget{true};            // false：changedRoles 不看位置的變化（規則的 retarget）
  std::string spec;               // 角色 TaskSpec（JSON）：{"template", "role", "steps", "report_policy"?}
  // 站位（2026-12-07）：agent 真正站的地方＝第一個 go_to 的位置（有 standoff 的是 stand，否則是 x, y）
  double station_x{0.0}, station_y{0.0};
  // 看的目標（inspect 等的 location：事件位置或設備，2026-12-09）：站在固定觀察點的角色（front／rear），任務點不動、
  // 但入侵者走了，要看的地方跟著變 —— changedRoles 也比它（retarget 時）
  double look_x{0.0}, look_y{0.0};
  // 站位離別的進行中任務太近、又挪不開（ExpandOptions::occupied）：擋住它的那一個；空 = 沒有
  std::string blocked_by;         // 標籤（事件 角色）
  std::uint64_t blocked_task{0};
  int blocked_priority{-1};
};

// 別的進行中任務的站位（2026-12-07，任務點太近 → agent 互相避讓、晃動）：event_manager 展開時帶進來
struct Station
{
  std::string platform;           // uav、quadruped、any
  double x{0.0}, y{0.0};
  std::string label;              // 「事件 角色」，log 用
  std::uint64_t task_id{0};
  int priority{3};
};

struct Plan
{
  bool ok{false};
  std::string code;               // 錯誤碼：UNKNOWN_EVENT_TYPE、UNKNOWN_RULE、BAD_LOCATION、SPEC_INVALID、FLEET_INFEASIBLE
  std::string reason;
  std::string rule;
  std::string event_id;
  std::string event_type;
  std::uint16_t incident_revision{0};
  std::string zone;               // 事件所在區域
  std::vector<PlannedRole> roles;
  std::vector<std::string> warnings;   // TaskSpec 檢查的警告、ENDURANCE、optional 角色沒有能做的載具…
  std::string json;               // 整組（registry/api.md 第 4 節的格式，給日誌、控制中心）
};

// 站位、安全錨點離禁入區邊線的距離預設（m，2026-11-30）：機身半徑 0.45 + 裕度約 0.3（Nav2 的禁區層經過膨脹，
// 0.5 m 時站位落在膨脹的高代價區，狗到不了）。event_manager 參數 zone_clearance_m 可以改
constexpr double kZoneClearance = 0.8;

// 站位之間的間距（2026-12-07，使用者定）：無人機、狗都 2 m。PDF 只定義 agent 和物件的安全距離（2-1b 第三節），
// agent 之間沿用避碰參數：無人機 miss_clearance 1.5 m、狗機身 0.9 m＋Nav2 膨脹 0.7 m
constexpr double kStationSeparation = 2.0;
// 沒有 standoff 的角色（站位＝觀察點）最多挪這麼遠，再遠就看不到原本要看的東西
constexpr double kStationShiftMax = 5.0;

struct ExpandOptions
{
  double zone_clearance_m{kZoneClearance};   // 站位、安全錨點離禁入區邊線至少這麼遠
  // 別的進行中任務的站位：同平台（或任一邊是 any）的站位要隔 station_separation_m；挪不開 → PlannedRole::blocked_*
  // （2-1 驗收情境 8「移到可達觀察點」、情境 5「兩事件同時：依優先級，P0 先處理」）
  std::vector<Station> occupied;
  double station_separation_m{kStationSeparation};
  std::string rule;               // 空 = 事件類型的 default_rule
  std::vector<cbba_core::AgentId> available;   // 機隊可行性只看這些（空 = fleet.yaml 全部）
};

Plan expand(const Incident & incident, const EventRules & rules, const swarm_cbba::Registry & registry,
  const swarm_cbba::Site & site, const ExpandOptions & options = ExpandOptions{});

// 包含 (x, y) 的區域裡面積最小的（yard：Z_YARD 包住全部，高壓區在裡面）；沒有 → 空字串
std::string zoneAt(const swarm_cbba::Site & site, double x, double y);

// (x, y) 在這個平台（uav、quadruped）的禁入區 → 區域 id；不在、平台是 any → 空字串
std::string forbiddenZone(const swarm_cbba::Site & site, const std::string & platform, double x, double y);

// 離 (x, y) 最近、這個平台可以進而且離邊線 ≥ clearance 的點（由內往外繞圈找，半徑每 0.5 m、最遠 30 m）；
// 本來就可以 → 原點；找不到 → nullopt
std::optional<std::array<double, 2>> safeAnchor(const swarm_cbba::Site & site, const std::string & platform,
  double x, double y, double clearance = kZoneClearance);

// 站位（2026-11-28）：離目標 (tx, ty) 至少 standoff、這個平台可以進（禁入區外、離邊線 ≥ clearance）的點。由近往遠（半徑每
// 0.5 m、多找 15 m），同一個半徑先找「背離最近的禁入區」的方向；找不到 → nullopt。狗 BT 不看禁區，原本由它依自己過來的
// 方向往後退 standoff，會退回禁區裡（itest demo：F_T2、F_M1 都走進高壓區）
std::optional<std::array<double, 2>> standPoint(const swarm_cbba::Site & site, const std::string & platform,
  double tx, double ty, double standoff, double clearance = kZoneClearance,
  const std::function<bool(double, double)> & extra = nullptr);

// (x, y) 太靠近哪一個站位（同平台、或任一邊是 any，距離 < separation）；沒有 → nullptr
const Station * crowdedBy(const std::vector<Station> & stations, const std::string & platform, double x, double y,
  double separation);

// 改版時要重新注入的角色：TaskSpec、位置（超過 retarget_m）或任務欄位不同的角色名稱（只動改了的角色，itest G6）。
// 規則寫 retarget: false 的角色不看位置與 go_to 座標的變化（追蹤目標的 UAV 靠 track_id 跟著走）
std::vector<std::string> changedRoles(const Plan & before, const Plan & after, double retarget_m = 3.0);

// 事件類型是 locate: asset（熱異常、儀表異常）時，偵測的位置 → 設備清單（devices.csv）裡最近的設備 id；超過 max_m 沒有 → 空字串。
// 2026-12-10：自動流程（偵測 → IncidentManager → 展開）原本沒填 incident.asset，範本的 {asset: "{incident.asset}"} 展不開
std::string nearestAsset(const swarm_cbba::Site & site, double x, double y, double max_m = 10.0);

}  // namespace swarm_events
