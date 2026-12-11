#include "uav_px4_bt/step_executor.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <sstream>

namespace uav_px4_bt
{

namespace
{
double horizontal(const Vec3 & a, const Vec3 & b) {return std::hypot(a.x - b.x, a.y - b.y);}

std::string num(double v, int digits = 2)
{
  char b[48];
  std::snprintf(b, sizeof(b), "%.*f", digits, v);
  return b;
}
}  // namespace

const char * platformStateName(PlatformState s)
{
  switch (s) {
    case PlatformState::LANDED: return "LANDED";
    case PlatformState::AIRBORNE: return "AIRBORNE";
    case PlatformState::EMERGENCY: return "EMERGENCY";
  }
  return "?";
}

UavStepExecutor::UavStepExecutor(UavContext & ctx, UavFlight & flight, StepConfig config)
: ctx_(ctx), flight_(flight), config_(config)
{
  flight_.setIdleFireWatch(0, 0.0);   // 待命時看到火也只回報偵測（watchFire），不建舊型的地面任務
}

PlatformState UavStepExecutor::platformState() const
{
  // 低電量返航、降落後停在地上（2026-12-09，UavFlight::setOffboardReturn）：電量不足，照舊是 EMERGENCY、不再起飛
  if (ctx_.battery_critical && flight_.phase() != FlightPhase::AIRBORNE) {
    return PlatformState::EMERGENCY;
  }
  switch (flight_.phase()) {
    case FlightPhase::AIRBORNE: return PlatformState::AIRBORNE;
    case FlightPhase::RTL:
    case FlightPhase::OVERRIDE: return PlatformState::EMERGENCY;
    case FlightPhase::GROUND:
    case FlightPhase::LANDING: return PlatformState::LANDED;
  }
  return PlatformState::LANDED;
}

std::string UavStepExecutor::emergencyCode() const
{
  if (platformState() != PlatformState::EMERGENCY) {
    return "";
  }
  return flight_.phase() == FlightPhase::RTL || ctx_.battery_critical ? "E_LOW_BATTERY" : "E_SAFETY_STOP";
}

std::string UavStepExecutor::emergencyDetail() const
{
  if (platformState() != PlatformState::EMERGENCY) {
    return "";
  }
  return flight_.phase() == FlightPhase::RTL || ctx_.battery_critical ? "低電量返航" : flight_.overrideReason();
}

bool UavStepExecutor::needsFlight() const
{
  const std::string & a = goal_.action;
  return a == "go_to" || a == "inspect" || a == "patrol" || a == "track";
}

void UavStepExecutor::enterWork(double now)
{
  const std::string & a = goal_.action;
  if (a == "patrol") {
    stage_ = Stage::PATROL;
    patrol_i_ = 0;
    patrol_loop_ = 0;
    const VehicleState v = ctx_.platform.vehicle();
    move_from_ = horizontal(v.position, goal_.waypoints.front());
  } else if (a == "track") {
    stage_ = Stage::TRACK;
    lock_start_ = -1.0;
    target_seen_ = now;
    last_target_ = goal_.location;
    sighted_ = false;
    sight_track_ = 0;
    pending_track_ = 0;
    ambiguous_logged_ = false;
  } else {
    stage_ = Stage::MOVE;
    move_from_ = goal_.has_location ? horizontal(ctx_.platform.vehicle().position, goal_.location) : 0.0;
  }
  flight_.leaveHold();
}

void UavStepExecutor::addSighting(const std::string & label, std::uint32_t track_id, const Vec3 & position, double now)
{
  for (auto & o : onboard_) {
    if (o.label == label && o.track_id == track_id) {
      o.position = position;
      o.t = now;
      return;
    }
  }
  onboard_.push_back(OnboardSighting{label, track_id, position, now});
  // 舊的丟掉（只留最近 track_sighting_age 的兩倍）
  onboard_.erase(std::remove_if(onboard_.begin(), onboard_.end(),
    [&](const OnboardSighting & o) {return now - o.t > 2.0 * config_.track_sighting_age;}), onboard_.end());
}

std::optional<UavStepExecutor::TrackedTarget> UavStepExecutor::trackedTarget() const
{
  if (!active_ || stage_ != Stage::TRACK || !sighted_) {
    return std::nullopt;
  }
  return TrackedTarget{last_target_, sight_track_, lock_start_ >= 0.0};
}

std::optional<Vec3> UavStepExecutor::trackTarget(double now)
{
  if (!goal_.target_agent) {
    const std::string cls = goal_.object.substr(0, goal_.object.find(':'));
    if (!sighted_) {
      // 接手：離參考位置（監視器的最新位置）track_handover_radius 內、唯一、同一個機上編號連續 track_confirm_s
      struct Candidate { const OnboardSighting * o; double d; };
      std::vector<Candidate> c;
      for (const auto & o : onboard_) {
        if (o.label != cls || now - o.t > config_.track_sighting_age) {
          continue;
        }
        const double d = horizontal(o.position, goal_.location);
        if (d <= config_.track_handover_radius) {
          c.push_back({&o, d});
        }
      }
      std::sort(c.begin(), c.end(), [](const Candidate & a, const Candidate & b) {return a.d < b.d;});
      if (c.size() >= 2 && c[1].d - c[0].d < config_.track_ambiguity_m) {
        if (!ambiguous_logged_) {
          ambiguous_logged_ = true;
          ctx_.platform.log("track：參考位置附近有 " + std::to_string(c.size()) + " 個 " + cls + "（機上編號 " +
            std::to_string(c[0].o->track_id) + "、" + std::to_string(c[1].o->track_id) + "），分不出哪個是監視器的目標，" +
            "先在參考位置上空等");
        }
        pending_track_ = 0;
        return goal_.location;
      }
      if (c.empty()) {
        pending_track_ = 0;
        return goal_.location;   // 還沒看到：目標最後出現的位置（閘道改版時 BT 重送這一步，位置跟著更新）
      }
      if (pending_track_ != c[0].o->track_id) {
        pending_track_ = c[0].o->track_id;
        pending_since_ = now;
      }
      if (now - pending_since_ < config_.track_confirm_s) {
        return goal_.location;
      }
      ambiguous_logged_ = false;
      const std::string inst = goal_.object.find(':') == std::string::npos ? std::string() :
        goal_.object.substr(goal_.object.find(':') + 1);
      ctx_.platform.log("track：接手" + (inst.empty() ? std::string() : " " + inst) + "：機上相機的 " + cls + "（機上編號 " +
        std::to_string(c[0].o->track_id) + "）離參考位置 " + num(c[0].d, 1) + " m、連續 " + num(config_.track_confirm_s, 1) +
        " s 對得上，改跟它");
      sighted_ = true;
      sight_track_ = c[0].o->track_id;
      target_seen_ = now;
      last_target_ = c[0].o->position;
      lock_start_ = -1.0;   // 鎖定＝跟上這個人（還沒接手時跟參考位置到位的不算）
      return last_target_;
    }
    // 已接手：先跟同一個 track_id；不見了就挑離目前目標最近、track_assoc_radius 內的（機上追蹤器換號）
    const OnboardSighting * best = nullptr;
    double best_d = config_.track_assoc_radius;
    for (const auto & o : onboard_) {
      if (o.label != cls || now - o.t > config_.track_sighting_age) {
        continue;
      }
      if (sight_track_ != 0 && o.track_id == sight_track_) {
        best = &o;
        break;
      }
      const double d = horizontal(o.position, last_target_);
      if (d <= best_d) {
        best = &o;
        best_d = d;
      }
    }
    if (best != nullptr) {
      if (best->track_id != sight_track_) {
        ctx_.platform.log("track：機上相機看到 " + cls + "（機上編號 " + std::to_string(best->track_id) + "）在 (" +
          num(best->position.x) + ", " + num(best->position.y) + ")，改跟它");
      }
      sighted_ = true;
      sight_track_ = best->track_id;
      target_seen_ = now;
      last_target_ = best->position;
      return last_target_;
    }
    if (now - target_seen_ > config_.track_lost_s) {
      return std::nullopt;
    }
    return last_target_;       // 短暫沒看到：照最後的位置
  }
  if (target_provider_) {
    if (const auto p = target_provider_(*goal_.target_agent)) {
      target_seen_ = now;
      last_target_ = *p;
      return p;
    }
  }
  if (now - target_seen_ > config_.track_lost_s) {
    return std::nullopt;
  }
  return last_target_;       // 短暫沒有更新：照最後的位置
}

double UavStepExecutor::param(const char * name, double fallback) const
{
  const auto it = goal_.params.find(name);
  if (it == goal_.params.end() || it->second.empty()) {
    return fallback;
  }
  char * end = nullptr;
  const double v = std::strtod(it->second.c_str(), &end);
  return *end == '\0' ? v : fallback;
}

double UavStepExecutor::altitude() const {return param("altitude_m", flight_.altitude());}

std::optional<StepOutcome> UavStepExecutor::start(const StepGoal & goal)
{
  const auto reject = [](const std::string & code, const std::string & detail) {
      StepOutcome o;
      o.status = StepStatus::FAILED;
      o.failure_code = code;
      o.detail = detail;
      return std::optional<StepOutcome>(o);
    };
  const std::string & a = goal.action;
  if (a != "go_to" && a != "inspect" && a != "wait" && a != "return_to_dock" && a != "patrol" && a != "track") {
    return reject("E_PRECONDITION", "uav_adapter 還不支援 " + a + "（目前 go_to、inspect、wait、return_to_dock、patrol、track）");
  }
  if (a == "patrol" && goal.waypoints.empty()) {
    return reject("E_PRECONDITION", "patrol 要 waypoints 或 area（area 要給 adapter 的 zones_file）");
  }
  if (a == "track" && !goal.target_agent && !goal.has_location) {
    return reject("E_PRECONDITION", "track 要目標：object \"agent:<機號>\"，或 location（目標最後出現的位置）");
  }
  if (a == "track" && goal.target_agent && !target_provider_) {
    return reject("E_PRECONDITION", "track 的 object 是鄰機，但 adapter 沒有鄰機位置（agent_presence）");
  }
  if (a == "go_to" && !goal.has_location) {
    return reject("E_PRECONDITION", "go_to 要給 location（座標）");
  }
  for (const char * k : {"altitude_m", "duration_s", "distance_m", "loops"}) {
    const auto it = goal.params.find(k);
    if (it != goal.params.end()) {
      char * end = nullptr;
      const double v = std::strtod(it->second.c_str(), &end);
      if (*end != '\0' || !(v > 0.0)) {
        return reject("E_PRECONDITION", a + " 的 " + k + " 要是正數：" + it->second);
      }
    }
  }
  if (a == "inspect") {
    const auto mode = goal.params.find("mode");
    if (mode != goal.params.end() && mode->second != "rgb") {
      return reject("E_PRECONDITION", "inspect 的 mode 只有 rgb（下視相機）：" + mode->second);
    }
  }
  const PlatformState ps = platformState();
  if (ps == PlatformState::EMERGENCY) {
    return reject(emergencyCode(), "平台在 EMERGENCY（" + emergencyDetail() + "），不接新的步驟");
  }
  // 同一個 track 改版（監視器看到目標移動，BT 重送這一步）：追蹤狀態沿用，只換參考位置。
  // 手上正在做，或剛被取消（BT 改版時先取消舊的 goal 再送新的）
  const bool same_step = stage_ == Stage::TRACK && a == "track" && !goal.target_agent && !goal_.target_agent &&
    goal.task_id != 0 && goal.task_id == goal_.task_id && goal.step_id == goal_.step_id;
  const bool resumed = !active_ && same_step && track_cancel_task_ == goal.task_id &&
    track_cancel_step_ == goal.step_id && ctx_.platform.timeNow() - track_cancel_t_ <= config_.track_resume_s;
  const bool same_track = (active_ && same_step) || resumed;
  if (active_) {
    finish(StepStatus::CANCELED, "", same_track ? "被新的 goal 取代（同一個 track 改版，追蹤狀態沿用）" : "被新的 goal 取代");
  }
  if (same_track) {
    goal_ = goal;
    active_ = true;
    seen_in_step_.clear();
    flight_.leaveHold();
    std::string note;
    if (sighted_ && horizontal(last_target_, goal_.location) > config_.track_assoc_radius) {
      note = "，離正在跟的目標 " + num(horizontal(last_target_, goal_.location), 1) + " m（> " +
        num(config_.track_assoc_radius, 0) + " m）：跟錯了，重新接手";
      sighted_ = false;
      sight_track_ = 0;
      lock_start_ = -1.0;
      pending_track_ = 0;
      last_target_ = goal_.location;
      target_seen_ = ctx_.platform.timeNow();
    }
    ctx_.platform.log("步驟 " + std::to_string(goal_.step_id) + " track：改版，參考位置更新為 (" + num(goal_.location.x, 1) +
      ", " + num(goal_.location.y, 1) + ")" + note);
    return std::nullopt;
  }
  goal_ = goal;
  active_ = true;   // outcome_ 不清：被取代的舊步驟剛記下 CANCELED，節點要拿去結束舊的 goal
  seen_in_step_.clear();
  extra_findings_.clear();
  patrol_loops_ = std::max(1, static_cast<int>(param("loops", 1.0)));
  const double now = ctx_.platform.timeNow();
  started_ = now;
  const VehicleState v = ctx_.platform.vehicle();
  move_from_ = goal_.has_location ? horizontal(v.position, goal_.location) : 0.0;
  if (needsFlight() && ps == PlatformState::LANDED) {
    flight_.setStayLanded(false);   // 平台內部步驟：自動起飛
    stage_ = Stage::TAKEOFF;
  } else if (a == "wait") {
    stage_ = Stage::HOLD;
    hold_start_ = now;
    hold_at_ = {v.position.x, v.position.y, altitude()};
  } else if (a == "return_to_dock" && ps == PlatformState::LANDED) {
    stage_ = Stage::LAND;   // 已經在地上：下一個 tick 就成功
  } else {
    enterWork(now);
  }
  if (a == "return_to_dock") {
    move_from_ = horizontal(v.position, flight_.home());
  }
  flight_.leaveHold();
  // 逾時：給了就照給的；沒給依距離、停留時間估
  const double duration = a == "inspect" ? param("duration_s", config_.inspect_duration) :
    a == "wait" ? param("duration_s", config_.wait_duration) :
    a == "track" ? param("duration_s", config_.track_duration) + config_.track_lost_s : 0.0;
  const double speed = std::max(ctx_.config.cbf.max_speed, 0.1);
  double route = move_from_;
  if (a == "patrol") {   // 整條路線 × 圈數
    route = horizontal(v.position, goal_.waypoints.front());
    double ring = 0.0;
    for (std::size_t i = 0; i < goal_.waypoints.size(); ++i) {
      ring += horizontal(goal_.waypoints[i], goal_.waypoints[(i + 1) % goal_.waypoints.size()]);
    }
    route += ring * patrol_loops_;
  } else if (a == "track" && goal_.has_location) {
    route = horizontal(v.position, goal_.location);
  }
  const double estimate = route / speed * 2.0 + duration + config_.timeout_margin +
    (ps == PlatformState::LANDED ? config_.timeout_margin : 0.0);
  deadline_ = now + (goal_.timeout_s > 0.0 ? goal_.timeout_s : estimate);
  char b[256];
  std::snprintf(b, sizeof(b), "步驟 %u %s：開始%s（逾時 %.0f s）", goal_.step_id, a.c_str(),
    goal_.has_location ? (" → (" + num(goal_.location.x, 1) + ", " + num(goal_.location.y, 1) + ")").c_str() : "",
    deadline_ - now);
  ctx_.platform.log(b);
  return std::nullopt;
}

void UavStepExecutor::cancel(const std::string & why)
{
  if (active_) {
    finish(StepStatus::CANCELED, "", why.empty() ? "取消" : why);
  }
}

std::optional<StepOutcome> UavStepExecutor::takeOutcome()
{
  auto o = outcome_;
  outcome_.reset();
  return o;
}

std::vector<FireSighting> UavStepExecutor::takeSightings()
{
  std::vector<FireSighting> out;
  out.swap(sightings_);
  return out;
}

void UavStepExecutor::finish(StepStatus status, const std::string & code, const std::string & detail)
{
  StepOutcome o;
  o.status = status;
  o.failure_code = code;
  o.detail = detail;
  if (!seen_in_step_.empty() || !extra_findings_.empty()) {
    std::ostringstream os;
    os << "[" << extra_findings_ << (extra_findings_.empty() || seen_in_step_.empty() ? "" : ",");
    for (std::size_t i = 0; i < seen_in_step_.size(); ++i) {
      const FireSighting & f = seen_in_step_[i];
      os << (i ? "," : "") << "{\"kind\":\"fire\",\"tag\":" << f.tag << ",\"confidence\":" << num(f.confidence) <<
        ",\"x\":" << num(f.position.x) << ",\"y\":" << num(f.position.y) << "}";
    }
    os << "]";
    o.findings_json = os.str();
  }
  outcome_ = o;
  active_ = false;
  if (status == StepStatus::CANCELED && stage_ == Stage::TRACK && goal_.task_id != 0) {
    track_cancel_task_ = goal_.task_id;   // 改版時 BT 會馬上重送同一步：track_resume_s 內沿用追蹤狀態
    track_cancel_step_ = goal_.step_id;
    track_cancel_t_ = ctx_.platform.timeNow();
  } else {
    track_cancel_task_ = 0;
  }
  ctx_.platform.setTaskHover(false);
  const char * names[] = {"成功", "失敗", "取消", "逾時"};
  ctx_.platform.log("步驟 " + std::to_string(goal_.step_id) + " " + goal_.action + "：" +
    names[static_cast<int>(status)] + (code.empty() ? "" : "（" + code + "）") + (detail.empty() ? "" : "：" + detail));
}

void UavStepExecutor::watchFire(double now)
{
  if (config_.fire_tag == 0) {
    return;
  }
  for (const FireObservation & o : ctx_.platform.fireObservations()) {
    if (o.tag_id != config_.fire_tag || o.confidence < config_.fire_min_confidence ||
      o.frames < config_.fire_min_frames || now - o.received > config_.fire_max_age)
    {
      continue;
    }
    FireSighting f{o.position, o.tag_id, o.confidence, now};
    if (active_ && goal_.action == "inspect" && stage_ == Stage::HOLD &&
      std::none_of(seen_in_step_.begin(), seen_in_step_.end(),
      [&](const FireSighting & s) {return horizontal(s.position, f.position) < config_.fire_dedup_radius;}))
    {
      seen_in_step_.push_back(f);
    }
    const auto known = std::find_if(reported_fires_.begin(), reported_fires_.end(),
        [&](const Reported & r) {return horizontal(r.position, f.position) < config_.fire_dedup_radius;});
    if (known != reported_fires_.end()) {
      if (now - known->last >= config_.detection_period) {   // 還看得到：串流照送（event_manager 要持續的偵測）
        known->last = now;
        sightings_.push_back(f);
      }
      continue;
    }
    reported_fires_.push_back({f.position, now});
    sightings_.push_back(f);
    ctx_.platform.log("看到火（tag " + std::to_string(f.tag) + "，confidence " + num(f.confidence) + "）在 (" +
      num(f.position.x, 1) + ", " + num(f.position.y, 1) + ")：回報偵測給閘道（看得到就每 " + num(config_.detection_period, 1) +
        " s 一次；不轉向、不建任務）");
  }
}

bool UavStepExecutor::flyTo(const Vec3 & goal, double now)
{
  // 目標在禁飛區裡（2026-12-08）：飛到邊線外最近的點就算到（moveTo 也是飛去那裡）
  const Vec3 target = ctx_.reachable(goal);
  const double d = ctx_.moveTo(goal);
  const double speed = std::max(ctx_.config.cbf.max_speed, 0.1);
  ctx_.setExec(ExecMode::NAVIGATING, d / speed, nullptr);
  feedback_.phase = "moving";
  const double share = goal_.action == "inspect" ? 0.8 : 0.95;
  feedback_.progress = move_from_ > 1e-6 ? share * std::clamp(1.0 - d / move_from_, 0.0, 1.0) : 0.0;
  (void)now;
  return horizontal(ctx_.platform.vehicle().position, target) < ctx_.config.reach_tolerance &&
         std::fabs(ctx_.platform.vehicle().position.z - target.z) < 1.0;
}

void UavStepExecutor::tick(FlightEvent event)
{
  const double now = ctx_.platform.timeNow();
  const FlightPhase phase = flight_.phase();
  if (phase == FlightPhase::AIRBORNE) {
    watchFire(now);
  }
  if (!active_) {
    feedback_ = {"idle", 0.0};
    if (phase == FlightPhase::AIRBORNE) {
      flight_.loiter();
    }
    return;
  }
  // 平台出事：中止
  if (phase == FlightPhase::RTL || event == FlightEvent::BATTERY_RTL) {
    finish(StepStatus::FAILED, "E_LOW_BATTERY", "低電量返航");
    return;
  }
  if (phase == FlightPhase::OVERRIDE || event == FlightEvent::TAKEOVER || event == FlightEvent::FAILSAFE) {
    finish(StepStatus::FAILED, "E_SAFETY_STOP", std::string("平台在 EMERGENCY（") + flight_.overrideReason() + "）");
    return;
  }
  if (now > deadline_) {
    finish(StepStatus::TIMEOUT, "E_TIMEOUT", "超過 " + num(deadline_ - started_, 0) + " s");
    return;
  }
  const std::string & a = goal_.action;
  switch (stage_) {
    case Stage::TAKEOFF:
      feedback_ = {"takeoff", 0.0};
      if (phase == FlightPhase::AIRBORNE) {
        enterWork(now);
      } else if (event == FlightEvent::LANDED || (phase == FlightPhase::GROUND && flight_.stayLanded())) {
        flight_.setStayLanded(false);
      }
      return;
    case Stage::MOVE: {
      Vec3 target;
      if (a == "return_to_dock") {
        target = {flight_.home().x, flight_.home().y, flight_.altitude()};
      } else if (goal_.has_location) {
        target = {goal_.location.x, goal_.location.y, altitude()};
      } else {
        const Vec3 p = ctx_.platform.vehicle().position;   // inspect 沒給 location：就地
        target = {p.x, p.y, altitude()};
      }
      if (!flyTo(target, now)) {
        return;
      }
      if (a == "go_to") {
        feedback_.progress = 1.0;
        finish(StepStatus::SUCCEEDED, "", "到達 (" + num(target.x, 1) + ", " + num(target.y, 1) + ", " + num(target.z, 1) + ")");
      } else if (a == "return_to_dock") {
        stage_ = Stage::LAND;
        flight_.land();
      } else {
        stage_ = Stage::HOLD;
        hold_start_ = now;
        hold_at_ = target;
        ctx_.platform.setTaskHover(true);
      }
      return;
    }
    case Stage::HOLD: {
      const double duration = param("duration_s", a == "inspect" ? config_.inspect_duration : config_.wait_duration);
      if (phase == FlightPhase::AIRBORNE) {
        ctx_.moveTo(hold_at_);
      }
      ctx_.setExec(ExecMode::EXECUTING, std::max(duration - (now - hold_start_), 0.0), nullptr);
      feedback_.phase = a == "inspect" ? "capturing" : "waiting";
      feedback_.progress = (a == "inspect" ? 0.8 : 0.0) +
        (a == "inspect" ? 0.2 : 1.0) * std::clamp((now - hold_start_) / std::max(duration, 1e-6), 0.0, 1.0);
      if (now - hold_start_ >= duration) {
        finish(StepStatus::SUCCEEDED, "", a == "inspect" ? "看了 " + num(duration, 1) + " s，" +
          std::to_string(seen_in_step_.size()) + " 個火點" : "等了 " + num(duration, 1) + " s");
      }
      return;
    }
    case Stage::PATROL: {
      const std::size_t n = goal_.waypoints.size();
      const Vec3 & w = goal_.waypoints[patrol_i_];
      const bool reached = flyTo({w.x, w.y, altitude()}, now);
      feedback_.phase = "patrolling";
      feedback_.progress = static_cast<double>(patrol_loop_ * n + patrol_i_) / static_cast<double>(patrol_loops_ * n);
      if (!reached) {
        return;
      }
      if (++patrol_i_ >= n) {
        patrol_i_ = 0;
        if (++patrol_loop_ >= patrol_loops_) {
          feedback_.progress = 1.0;
          finish(StepStatus::SUCCEEDED, "", "巡了 " + std::to_string(n) + " 點 × " + std::to_string(patrol_loops_) + " 圈");
        }
      }
      return;
    }
    case Stage::TRACK: {
      const auto target = trackTarget(now);
      if (!target) {
        finish(StepStatus::FAILED, "E_TARGET_LOST", (goal_.target_agent ? std::string("目標位置 ") :
          std::string("機上相機 ")) + num(config_.track_lost_s, 0) + " s 沒有看到目標");
        return;
      }
      // 跟隨點：目標旁 distance_m，在「目標 → 自己」的方向上（從哪邊來就停在哪邊，不繞到另一邊）
      const double dist = param("distance_m", config_.track_distance);
      const Vec3 me = ctx_.platform.vehicle().position;
      double dx = me.x - target->x;
      double dy = me.y - target->y;
      const double d = std::hypot(dx, dy);
      if (d < 0.1) {
        dx = 1.0;
        dy = 0.0;
      } else {
        dx /= d;
        dy /= d;
      }
      // 目標走進禁飛區（2026-12-08）：停在邊線外最近的點（看得到就繼續跟，看不到 track_lost_s 後 E_TARGET_LOST）
      const Vec3 follow = ctx_.reachable({target->x + dx * dist, target->y + dy * dist, altitude()});
      ctx_.moveTo(follow);
      ctx_.setExec(ExecMode::EXECUTING, -1.0, nullptr);
      feedback_.phase = "tracking";
      const double duration = param("duration_s", config_.track_duration);
      if (lock_start_ < 0.0 && horizontal(me, follow) < config_.track_lock_radius) {
        lock_start_ = now;
        ctx_.platform.log("track：鎖定目標" + (goal_.target_agent ? " agent " + std::to_string(*goal_.target_agent) :
          std::string(" ") + goal_.object) + "，跟 " + num(duration, 0) + " s");
      }
      feedback_.progress = lock_start_ < 0.0 ? 0.0 : std::clamp((now - lock_start_) / std::max(duration, 1e-6), 0.0, 1.0);
      if (lock_start_ >= 0.0 && now - lock_start_ >= duration) {
        extra_findings_ = "{\"kind\":\"track\",\"object\":\"" + goal_.object + "\",\"onboard_track_id\":" +
          std::to_string(sight_track_) + ",\"duration_s\":" + num(duration, 1) +
          ",\"distance_m\":" + num(dist, 1) + ",\"x\":" + num(target->x) + ",\"y\":" + num(target->y) + "}";
        feedback_.progress = 1.0;
        finish(StepStatus::SUCCEEDED, "", "跟了 " + num(duration, 1) + " s");
      }
      return;
    }
    case Stage::LAND:
      feedback_ = {"landing", 0.95};
      if (phase == FlightPhase::GROUND) {
        feedback_.progress = 1.0;
        finish(StepStatus::SUCCEEDED, "", "已降落在起降點");
      }
      return;
  }
}

}  // namespace uav_px4_bt
