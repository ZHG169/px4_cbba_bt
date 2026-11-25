// 角色的「已到場」要不要保留（2026-11-25，〈CBBA 指派、釋放與事件狀態確認設計〉第 1～3、5 節；docs/l5_l6_plan.md 4.7）
//
// 事件狀態不能只看「目前誰持有任務」：持有者換掉時，要看它**為什麼**被釋放（閘道 assignments 的 TASK_RELEASE 紀錄），
// 再用載具的位置與狀態新鮮度（閘道的 agent_presence）確認它是不是還在現場：
//   PREEMPTED、BATTERY_LOW、REVISION_CHANGED、TASK_CANCELLED、EXECUTION_FAILED  → 立即清掉到場
//   MANUAL_TAKEOVER     → 在現場半徑內、狀態沒失聯、接管不超過 manual_takeover_max_s 才保留（離開半徑立即清）
//   EMERGENCY_STOP      → 在現場半徑內、狀態沒失聯就保留，但只算到場（不算執行中），並發一次安全告警
//   LOST_COMMUNICATION  → 狀態超過 lost_communication_s 沒更新就清
//   UNKNOWN（只看到持有者換了）→ 寬限 unknown_reason_s，期間收到明確的原因就照它，否則清
// 目前持有者的有效進度（到場、執行中）也要它的狀態沒失聯：超過 state_timeout_s 算「不確定」（照樣保留），
// 超過 lost_communication_s 不再算到場（避免離線的載具永遠留在 ON_SITE）。
// 不依賴 ROS：event_manager 節點把 assignments、agent_presence 整理好給它，每次收到與定時（寬限期到期）都呼叫 update。
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <string>

#include "cbba_core/cbba_comm.hpp"
#include "swarm_events/incident_manager.hpp"

namespace swarm_events
{

struct PresenceConfig
{
  double onsite_radius_m{5.0};          // 離角色的任務點這麼近才算在現場（大於站開距離 2.5 m）
  double state_timeout_s{1.5};          // 狀態超過這麼久沒更新：不能再稱為確認在場（不確定，照樣保留）
  double manual_takeover_max_s{60.0};   // 平板接管最多保留多久
  double lost_communication_s{10.0};    // 狀態超過這麼久沒更新：清掉到場
  double unknown_reason_s{5.0};         // 原因不明的寬限
};

// 一台載具最近的狀態（agent_presence）；age_s 是到現在過了多久
struct AgentSeen
{
  double x{0.0};
  double y{0.0};
  double age_s{0.0};
};

// 一個角色任務的觀察（節點從閘道的 assignments 整理）
struct RoleObservation
{
  RoleState base{RoleState::PLANNED};   // 目前正式指派的有效進度（節點的 roleOf）
  std::uint16_t assignee{0};
  std::uint64_t assign_version{0};
  bool has_release{false};              // 最近一次正式指派的結束
  std::uint16_t released_executor{0};
  std::uint64_t released_version{0};
  cbba_core::ReleaseReason release_reason{cbba_core::ReleaseReason::UNKNOWN};
  double site_x{0.0};                   // 角色的任務點（展開時的位置）
  double site_y{0.0};
};

struct PresenceResult
{
  RoleState state{RoleState::PLANNED};
  std::string note;    // 這次有變化時的說明（開始保留、清掉、不確定），給 log
  std::string alert;   // 要通知值班的（急停的安全告警），每次保留只一則
};

class PresenceTracker
{
public:
  explicit PresenceTracker(PresenceConfig config = PresenceConfig{}) : config_(config) {}

  // seen(agent)：那台的最近狀態；沒有時 nullopt
  PresenceResult update(std::uint64_t task, const RoleObservation & obs,
    const std::function<std::optional<AgentSeen>(std::uint16_t)> & seen, double now);
  void forget(std::uint64_t task) {memory_.erase(task);}
  const PresenceConfig & config() const {return config_;}

private:
  struct Arrived
  {
    std::uint16_t agent{0};
    std::uint64_t version{0};
    bool held{false};            // 已經不是有效進度、在依原因保留
    double held_since{0.0};
    cbba_core::ReleaseReason reason{cbba_core::ReleaseReason::UNKNOWN};
    bool alerted{false};
    bool uncertain{false};       // 目前持有者的狀態超過 state_timeout_s
    bool lost{false};            // 目前持有者的狀態超過 lost_communication_s（已經記過）
  };

  bool near(const std::optional<AgentSeen> & s, const RoleObservation & obs) const;

  PresenceConfig config_;
  std::map<std::uint64_t, Arrived> memory_;
};

}  // namespace swarm_events
