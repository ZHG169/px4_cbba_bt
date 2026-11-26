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
  return flight_.phase() == FlightPhase::RTL ? "E_LOW_BATTERY" : "E_SAFETY_STOP";
}

std::string UavStepExecutor::emergencyDetail() const
{
  if (platformState() != PlatformState::EMERGENCY) {
    return "";
  }
  return flight_.phase() == FlightPhase::RTL ? "低電量返航" : flight_.overrideReason();
}

bool UavStepExecutor::needsFlight() const
{
  return goal_.action == "go_to" || goal_.action == "inspect";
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
  if (a != "go_to" && a != "inspect" && a != "wait" && a != "return_to_dock") {
    return reject("E_PRECONDITION", "uav_adapter 還不支援 " + a + "（目前 go_to、inspect、wait、return_to_dock）");
  }
  if (a == "go_to" && !goal.has_location) {
    return reject("E_PRECONDITION", "go_to 要給 location（座標）");
  }
  for (const char * k : {"altitude_m", "duration_s"}) {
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
  if (active_) {
    finish(StepStatus::CANCELED, "", "被新的 goal 取代");
  }
  goal_ = goal;
  active_ = true;   // outcome_ 不清：被取代的舊步驟剛記下 CANCELED，節點要拿去結束舊的 goal
  seen_in_step_.clear();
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
    stage_ = Stage::MOVE;
  }
  if (a == "return_to_dock") {
    move_from_ = horizontal(v.position, flight_.home());
  }
  flight_.leaveHold();
  // 逾時：給了就照給的；沒給依距離、停留時間估
  const double duration = a == "inspect" ? param("duration_s", config_.inspect_duration) :
    a == "wait" ? param("duration_s", config_.wait_duration) : 0.0;
  const double speed = std::max(ctx_.config.cbf.max_speed, 0.1);
  const double estimate = move_from_ / speed * 2.0 + duration + config_.timeout_margin +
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
  if (!seen_in_step_.empty()) {
    std::ostringstream os;
    os << "[";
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
    if (std::any_of(reported_fires_.begin(), reported_fires_.end(),
      [&](const Vec3 & p) {return horizontal(p, f.position) < config_.fire_dedup_radius;}))
    {
      continue;
    }
    reported_fires_.push_back(f.position);
    sightings_.push_back(f);
    ctx_.platform.log("看到火（tag " + std::to_string(f.tag) + "，confidence " + num(f.confidence) + "）在 (" +
      num(f.position.x, 1) + ", " + num(f.position.y, 1) + ")：回報偵測給閘道（不轉向、不建任務）");
  }
}

bool UavStepExecutor::flyTo(const Vec3 & target, double now)
{
  const double d = ctx_.moveTo(target);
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
        stage_ = Stage::MOVE;
        move_from_ = goal_.has_location ? horizontal(ctx_.platform.vehicle().position, goal_.location) : 0.0;
        flight_.leaveHold();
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
