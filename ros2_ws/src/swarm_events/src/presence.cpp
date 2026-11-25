#include "swarm_events/presence.hpp"

#include <cmath>
#include <sstream>

namespace swarm_events
{

namespace
{
std::string num(double v)
{
  std::ostringstream os;
  os.setf(std::ios::fixed);
  os.precision(1);
  os << v;
  return os.str();
}

bool arrivedState(RoleState s)
{
  return s == RoleState::ARRIVED || s == RoleState::EXECUTING;
}
}  // namespace

bool PresenceTracker::near(const std::optional<AgentSeen> & s, const RoleObservation & obs) const
{
  return s && std::hypot(s->x - obs.site_x, s->y - obs.site_y) <= config_.onsite_radius_m;
}

PresenceResult PresenceTracker::update(std::uint64_t task, const RoleObservation & obs,
  const std::function<std::optional<AgentSeen>(std::uint16_t)> & seen, double now)
{
  using cbba_core::ReleaseReason;
  PresenceResult out;
  out.state = obs.base;

  // ---- 目前持有者有有效的到場進度：記住它；它的狀態失聯太久就不算 ----
  if (arrivedState(obs.base)) {
    Arrived & a = memory_[task];
    if (a.agent != obs.assignee || a.version != obs.assign_version || a.held) {
      a = Arrived{};
      a.agent = obs.assignee;
      a.version = obs.assign_version;
    }
    const auto s = seen(obs.assignee);
    if (s && s->age_s > config_.lost_communication_s) {
      out.state = RoleState::ASSIGNED;
      if (!a.lost) {   // 每 200 ms 都會檢查：只記一則
        a.lost = true;
        out.note = "載具 " + std::to_string(obs.assignee) + " 的狀態 " + num(s->age_s) + " s 沒更新（> " +
          num(config_.lost_communication_s) + " s）：不再算到場";
      }
      return out;
    }
    a.lost = false;
    const bool uncertain = s && s->age_s > config_.state_timeout_s;
    if (uncertain != a.uncertain) {
      a.uncertain = uncertain;
      out.note = uncertain ? "載具 " + std::to_string(obs.assignee) + " 的狀態 " + num(s->age_s) +
        " s 沒更新：到場不確定（照樣保留）" : "載具 " + std::to_string(obs.assignee) + " 的狀態恢復更新";
    }
    return out;
  }

  // ---- 沒有有效的到場進度：之前到場的那一次指派為什麼不見了 ----
  const auto it = memory_.find(task);
  if (it == memory_.end()) {
    return out;
  }
  Arrived & a = it->second;
  if (a.agent == obs.assignee && a.version == obs.assign_version) {
    memory_.erase(it);   // 同一次指派、進度退回（改版重新出發）：照進度
    return out;
  }
  ReleaseReason reason = ReleaseReason::UNKNOWN;
  if (obs.has_release && obs.released_executor == a.agent && obs.released_version == a.version) {
    reason = obs.release_reason;
  }
  if (!a.held) {
    a.held = true;
    a.held_since = now;
  }
  const bool reason_changed = reason != a.reason;
  a.reason = reason;
  const auto s = seen(a.agent);
  const double since = now - a.held_since;
  bool keep = false;
  std::string why;
  switch (reason) {
    case ReleaseReason::MANUAL_TAKEOVER:
      keep = near(s, obs) && s->age_s <= config_.lost_communication_s && since <= config_.manual_takeover_max_s;
      why = !near(s, obs) ? "平板接管、已離開現場半徑" : since > config_.manual_takeover_max_s ?
        "平板接管超過 " + num(config_.manual_takeover_max_s) + " s" : "平板接管";
      break;
    case ReleaseReason::EMERGENCY_STOP:
      keep = near(s, obs) && s->age_s <= config_.lost_communication_s;
      why = keep ? "急停在現場" : "急停、不在現場或狀態失聯";
      break;
    case ReleaseReason::LOST_COMMUNICATION:
      keep = s && s->age_s <= config_.lost_communication_s;
      why = "失聯";
      break;
    case ReleaseReason::UNKNOWN:
      keep = since <= config_.unknown_reason_s;
      why = "原因不明（只看到持有者換了）";
      break;
    default:
      keep = false;   // 搶占、電量、改版、取消、執行失敗：載具要離開了
      why = cbba_core::releaseReasonName(reason);
      break;
  }
  const std::string who = "載具 " + std::to_string(a.agent) + " 的指派 v" + std::to_string(a.version);
  if (!keep) {
    out.note = who + " 結束（" + why + "）：清掉到場";
    memory_.erase(it);
    return out;
  }
  out.state = RoleState::ARRIVED;   // 保留的一律只算到場（急停：停止執行中）
  if (reason_changed || since == 0.0) {
    out.note = who + " 結束（" + why + "）：暫時保留到場";
  }
  if (reason == ReleaseReason::EMERGENCY_STOP && !a.alerted) {
    a.alerted = true;
    out.alert = "安全告警：載具 " + std::to_string(a.agent) + " 在現場急停（任務已釋放，事件維持 ON_SITE，請確認現場）";
  }
  return out;
}

}  // namespace swarm_events
