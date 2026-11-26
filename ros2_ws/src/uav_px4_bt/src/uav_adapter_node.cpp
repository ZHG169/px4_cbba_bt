// 無人機的 uav_adapter（2026-11-26，2-1b M1 第二步；架構見 include/uav_px4_bt/step_executor.hpp 開頭）
//
// 接管 PX4：起飛、降落、避碰（CBF、路權、VO）、待命（飛回起降點上空）、低電量返航、被接管都在這裡（Px4Platform＋UavFlight＋
// UavContext，和正式 BT 同一套）。對外只提供一個標準 Action：
//   /<ns>/execute_step（swarm_interfaces/ExecuteStep）  BT 的 ExecuteSteps 依序呼叫；同時只執行一個 goal，新的 goal 取代舊的
//                                                     （舊的結果 CANCELED、detail「被新的 goal 取代」）；可以取消
//   /<ns>/detection（swarm_interfaces/Detection）      飛行途中、待命時看到的火（apriltag_fire），cbba_node 轉給閘道
//   /<ns>/platform_state（std_msgs/String，JSON）       平台狀態（2026-11-26，第二步）：BT 沒有 goal 時也要知道能不能出價
//                                                     （LANDED、AIRBORNE → AUTO；EMERGENCY → MANUAL）、手上的任務要不要交還。
//                                                     {"state", "failure_code", "detail", "phase", "busy"}；變化時立刻、
//                                                     否則每 platform_state_period（1 s）；transient_local
// 和 uav_task_manager_node（舊的正式 BT）**不能同時跑**：兩個都會送 PX4 的 setpoint。
// location_json 只收座標（{"x", "y"[, "z"]} 或 {"frame": "map", ...}）：閘道的展開器已經把觀察點、設備、區域換成座標；
// return_to_dock 的 {"dock": id} 收下不用（回第一次起飛的位置）。
//
// 參數：Px4Platform 的（agent_id、px4_ns、ns、altitude、spawn_enu…）、CBF／運動平滑（Px4Platform::declareConfig）、
//   tick_period_ms（50）、min_battery（20）、return_home_delay（2；待命這麼久飛回起降點上空，負值 = 原地）、
//   takeoff_on_start（true：開機就起飛到巡檢高度，和舊 BT 一樣；false：停在地上，第一個要飛的步驟才起飛）、
//   inspect_duration（5）、wait_duration（5）、timeout_margin（30）、fire_tag（101；0 = 不看火）、feedback_period（0.5 s）、
//   platform_state_period（1 s）
#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <memory>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <swarm_interfaces/action/execute_step.hpp>
#include <std_msgs/msg/string.hpp>
#include <swarm_interfaces/msg/detection.hpp>
#include <yaml-cpp/yaml.h>

#include "uav_px4_bt/px4_platform.hpp"
#include "uav_px4_bt/skeleton/uav_flight.hpp"
#include "uav_px4_bt/step_executor.hpp"

namespace
{
std::atomic<bool> g_shutdown{false};
void onSignal(int) {g_shutdown = true;}
}  // namespace

namespace uav_px4_bt
{

using ExecuteStep = swarm_interfaces::action::ExecuteStep;
using GoalHandle = rclcpp_action::ServerGoalHandle<ExecuteStep>;

class UavAdapterNode : public rclcpp::Node
{
public:
  UavAdapterNode()
  : Node("uav_adapter")
  {
    const int tick_ms = declare_parameter<int>("tick_period_ms", 50);
    const double min_battery = declare_parameter<double>("min_battery", 20.0);
    const double return_home_delay = declare_parameter<double>("return_home_delay", 2.0);
    const bool takeoff_on_start = declare_parameter<bool>("takeoff_on_start", true);
    feedback_period_ = declare_parameter<double>("feedback_period", 0.5);
    state_period_ = declare_parameter<double>("platform_state_period", 1.0);
    StepConfig sc;
    sc.inspect_duration = declare_parameter<double>("inspect_duration", sc.inspect_duration);
    sc.wait_duration = declare_parameter<double>("wait_duration", sc.wait_duration);
    sc.timeout_margin = declare_parameter<double>("timeout_margin", sc.timeout_margin);
    sc.fire_tag = static_cast<unsigned>(declare_parameter<int>("fire_tag", static_cast<int>(sc.fire_tag)));
    const UavContextConfig cfg = Px4Platform::declareConfig(*this);
    sc.fire_dedup_radius = cfg.fire_dedup_radius;
    platform_ = std::make_unique<Px4Platform>(*this);
    ctx_ = std::make_unique<UavContext>(*platform_, cfg);
    flight_ = std::make_unique<UavFlight>(*ctx_, platform_->altitude(), min_battery, return_home_delay);
    flight_->setStayLanded(!takeoff_on_start);
    executor_ = std::make_unique<UavStepExecutor>(*ctx_, *flight_, sc);

    const std::string ns = "/" + platform_->ns();
    detection_pub_ = create_publisher<swarm_interfaces::msg::Detection>(ns + "/detection", rclcpp::QoS(50).reliable());
    state_pub_ = create_publisher<std_msgs::msg::String>(ns + "/platform_state",
      rclcpp::QoS(1).reliable().transient_local());
    server_ = rclcpp_action::create_server<ExecuteStep>(this, ns + "/execute_step",
        [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const ExecuteStep::Goal>) {
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](const std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
        [this](const std::shared_ptr<GoalHandle> h) {onGoal(h);});
    timer_ = create_wall_timer(std::chrono::milliseconds(tick_ms), [this]() {onTick();});
    RCLCPP_INFO(get_logger(), "uav%u adapter：%s/execute_step、%s/detection、platform_state；速度 %.1f m/s、返航電量 %.0f %%、%s；%s",
      platform_->agentId(), ns.c_str(), ns.c_str(), cfg.cbf.max_speed, min_battery,
      takeoff_on_start ? "開機起飛" : "停在地上等第一個要飛的步驟", platform_->describe().c_str());
  }

private:
  // ===== goal → StepGoal =====
  static bool parseLocation(const std::string & json, StepGoal & g, std::string & err)
  {
    if (json.empty()) {
      return true;
    }
    try {
      const YAML::Node n = YAML::Load(json);
      if (!n.IsMap()) {
        err = "location_json 要是物件";
        return false;
      }
      if (n["x"] && n["y"]) {
        g.location = {n["x"].as<double>(), n["y"].as<double>(), n["z"] ? n["z"].as<double>() : 0.0};
        g.has_location = true;
        return true;
      }
      if (n["dock"]) {
        return true;   // return_to_dock：回第一次起飛的位置
      }
      err = "uav_adapter 只收座標的 location（觀察點、設備、區域由閘道的展開器換成座標）：" + json;
      return false;
    } catch (const YAML::Exception & e) {
      err = std::string("location_json 讀不了：") + e.what();
      return false;
    }
  }

  static bool parseParams(const std::string & json, StepGoal & g, std::string & err)
  {
    if (json.empty()) {
      return true;
    }
    try {
      const YAML::Node n = YAML::Load(json);
      if (!n.IsMap()) {
        err = "params_json 要是物件";
        return false;
      }
      for (const auto & kv : n) {
        if (kv.second.IsScalar()) {
          g.params[kv.first.as<std::string>()] = kv.second.as<std::string>();
        }
      }
      return true;
    } catch (const YAML::Exception & e) {
      err = std::string("params_json 讀不了：") + e.what();
      return false;
    }
  }

  void onGoal(const std::shared_ptr<GoalHandle> h)
  {
    const auto goal = h->get_goal();
    StepGoal g;
    g.task_id = goal->task_id;
    g.step_id = goal->step_id;
    g.action = goal->action;
    g.object = goal->object;
    const rclcpp::Time deadline(goal->deadline, RCL_SYSTEM_TIME);
    if (deadline.nanoseconds() > 0) {
      g.timeout_s = std::max(0.1, (deadline - now()).seconds());
    }
    std::string err;
    std::optional<StepOutcome> rejected;
    if (!parseLocation(goal->location_json, g, err) || !parseParams(goal->params_json, g, err)) {
      StepOutcome o;
      o.status = StepStatus::FAILED;
      o.failure_code = "E_PRECONDITION";
      o.detail = err;
      rejected = o;
    } else {
      rejected = executor_->start(g);
    }
    if (rejected) {
      RCLCPP_WARN(get_logger(), "步驟 %u %s 拒絕：%s %s", g.step_id, g.action.c_str(), rejected->failure_code.c_str(),
        rejected->detail.c_str());
      finishHandle(h, *rejected);
      return;
    }
    // 新的 goal 取代舊的：舊的結果是 CANCELED（start 已經結束它）
    if (const auto old = executor_->takeOutcome(); old && handle_) {
      finishHandle(handle_, *old);
    }
    handle_ = h;
  }

  void finishHandle(const std::shared_ptr<GoalHandle> & h, const StepOutcome & o)
  {
    auto r = std::make_shared<ExecuteStep::Result>();
    r->status = static_cast<std::uint8_t>(o.status);
    r->failure_code = o.failure_code;
    r->findings_json = o.findings_json;
    r->detail = o.detail;
    if (!h->is_active()) {
      return;
    }
    switch (o.status) {
      case StepStatus::SUCCEEDED: h->succeed(r); break;
      case StepStatus::CANCELED:
        if (h->is_canceling()) {
          h->canceled(r);
        } else {
          h->abort(r);   // 被新的 goal 取代：不是這個 goal 自己要求取消的
        }
        break;
      default: h->abort(r); break;
    }
  }

  // ===== 每個 tick =====
  void onTick()
  {
    if (g_shutdown) {
      executor_->cancel("關機");
      if (const auto o = executor_->takeOutcome(); o && handle_) {
        finishHandle(handle_, *o);
      }
      rclcpp::shutdown();
      return;
    }
    if (handle_ && handle_->is_canceling() && executor_->active()) {
      executor_->cancel("取消");
    }
    platform_->beginTick();
    const FlightEvent ev = flight_->update();
    executor_->tick(ev);
    platform_->endTick();
    if (const auto o = executor_->takeOutcome(); o && handle_) {
      finishHandle(handle_, *o);
      handle_.reset();
    }
    publishSightings();
    publishFeedback();
    publishPlatformState();
  }

  void publishPlatformState()
  {
    const std::string state = platformStateName(executor_->platformState());
    const std::string code = executor_->emergencyCode();
    const std::string detail = executor_->emergencyDetail();
    const StepFeedback fb = executor_->feedback();
    const bool busy = executor_->active();
    // phase 每一步都在變，不算「變化」（否則幾乎每個 tick 都發）；只在狀態、原因、有沒有步驟改變時立刻發
    const std::string key = state + "|" + code + "|" + detail + "|" + (busy ? "1" : "0");
    const double t = now().seconds();
    if (key == last_state_key_ && t - last_state_pub_ < state_period_) {
      return;
    }
    if (key != last_state_key_) {
      RCLCPP_INFO(get_logger(), "平台狀態 %s%s", state.c_str(), code.empty() ? "" : ("（" + code + "，" + detail + "）").c_str());
    }
    last_state_key_ = key;
    last_state_pub_ = t;
    YAML::Emitter e;
    e << YAML::Flow << YAML::DoubleQuoted << YAML::BeginMap
      << YAML::Key << "state" << YAML::Value << state
      << YAML::Key << "failure_code" << YAML::Value << code
      << YAML::Key << "detail" << YAML::Value << detail
      << YAML::Key << "phase" << YAML::Value << fb.phase
      << YAML::Key << "busy" << YAML::Value << YAML::TrueFalseBool << busy
      << YAML::EndMap;
    std_msgs::msg::String m;
    m.data = e.c_str();
    state_pub_->publish(m);
  }

  void publishFeedback()
  {
    const double t = now().seconds();
    if (!handle_ || !handle_->is_active() || t - last_feedback_ < feedback_period_) {
      return;
    }
    last_feedback_ = t;
    auto f = std::make_shared<ExecuteStep::Feedback>();
    const StepFeedback fb = executor_->feedback();
    f->state = "running";
    f->progress = static_cast<float>(fb.progress);
    f->phase = fb.phase;
    f->platform_state = platformStateName(executor_->platformState());
    const VehicleState v = platform_->vehicle();
    f->pose.header.frame_id = "map";
    f->pose.header.stamp = now();
    f->pose.pose.position.x = v.position.x;
    f->pose.pose.position.y = v.position.y;
    f->pose.pose.position.z = v.position.z;
    f->pose.pose.orientation.w = 1.0;
    handle_->publish_feedback(f);
  }

  void publishSightings()
  {
    for (const FireSighting & s : executor_->takeSightings()) {
      swarm_interfaces::msg::Detection d;
      d.t = now();
      d.detector = "apriltag_fire";
      d.source = platform_->ns() + "/down_cam";
      d.label = "fire";
      d.score = static_cast<float>(s.confidence);
      d.track_id = s.tag;
      d.position_valid = true;
      d.position.x = s.position.x;
      d.position.y = s.position.y;
      d.position.z = 0.0;
      d.agent_id = platform_->agentId();
      d.detection_seq = ++detection_seq_;
      detection_pub_->publish(d);
    }
  }

  std::unique_ptr<Px4Platform> platform_;
  std::unique_ptr<UavContext> ctx_;
  std::unique_ptr<UavFlight> flight_;
  std::unique_ptr<UavStepExecutor> executor_;
  rclcpp_action::Server<ExecuteStep>::SharedPtr server_;
  std::shared_ptr<GoalHandle> handle_;
  rclcpp::Publisher<swarm_interfaces::msg::Detection>::SharedPtr detection_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  double feedback_period_{0.5};
  double last_feedback_{0.0};
  double state_period_{1.0};
  double last_state_pub_{0.0};
  std::string last_state_key_;
  std::uint32_t detection_seq_{0};
};

}  // namespace uav_px4_bt

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);
  try {
    rclcpp::spin(std::make_shared<uav_px4_bt::UavAdapterNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("uav_adapter"), "啟動失敗：%s", e.what());
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
