// 無人機的正式 BT 節點：機器狗端（伯宇）task_manager 骨架的 node 層。
// 2026-11-26 改成架構 A（2-1b M1 第二步，docs/uav_adapter_plan.md 第 3 節）：**不再控制 PX4**，
// 每一步交給 uav_adapter（/<ns>/execute_step）；起飛、待命、避碰、返航、降落、看火都在 adapter。
//
// 來源：docs/handoff_uav_2026-10-12/bt/task_manager/src/task_manager_node.cpp。照搬的部分（行為、log 字串相同）：
//   onTick（哨兵 FAILURE 一拍不算結束）、onCurrentTask（callback A）、kick（寫黑板後立刻 tick）、beginExternalRun、
//   releaseExternal、abortNow、finish、waypointInHand、關機訊號（先停任務再關）
// 和狗不同：
//   - 只執行新型任務：current_task.spec 的 steps 變成外部點的 tasks（skeleton/step_leaves.hpp 的 makeSpecWaypoint），
//     葉節點 ExecuteStep 經 StepPort（這裡的 RosStepPort）呼叫 adapter。spec 空的回 E_PRECONDITION（PERMANENT，同狗的 BAD_SPEC）
//   - 同 task_id 新 revision：從手上那一步起照新的 steps 重做（前面做完的不重做），哨兵 halt 舊的那一步
//   - gate：/<ns>/teammates（cbba_node）的 gates；角色組的任務還沒收到自己的 teammates 時當成還沒開
//   - task_progress：BT 直接發（和狗一樣）；里程碑依任務累積
//   - mode（/<ns>/bt_mode，px4_state_bridge 照抄進 robot_state）：急停 ESTOP；人工指派、adapter 的平台狀態 EMERGENCY
//     或沒收到平台狀態（platform_state_timeout）MANUAL；其他 AUTO——**停在地上（LANDED）也出價**，要飛的步驟 adapter 自動起飛
//   - adapter 變成 EMERGENCY 時：步驟執行中由 adapter 的結果交還（失敗碼）；在 gate 等待中由這裡交還
//     （低電量 E_LOW_BATTERY、被人接管 PREEMPTED_BY_MANUAL、PX4 失效保護 E_SAFETY_STOP）
//   - 人工指派 /<ns>/manual_override（照伯宇的 onManualOverride）：手上的 CBBA 點以 PREEMPTED_BY_MANUAL 交還、mode MANUAL →
//     go_to＋wait（duration_sec）→ 做完自動恢復 AUTO；clear 提早解除
//   - 急停 /<ns>/emergency_stop（參數 emergency_topic，各台分開）：樹 halt（取消 adapter 的 goal）、對 adapter 下長時間的
//     wait（原地懸停，不是降落）；解除時取消
//   - 沒有巡檢 yaml、/start_mission、TF、markers、Nav2 reaper
//
//   ROS  /<ns>/current_task、/<ns>/teammates（cbba_node → 這裡）；/<ns>/task_result、/<ns>/task_progress（→ cbba_node）
//        /<ns>/execute_step（Action client → uav_adapter）、/<ns>/platform_state（adapter → 這裡）；/<ns>/bt_mode（→ bridge）
#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/loggers/bt_cout_logger.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <swarm_interfaces/action/execute_step.hpp>
#include <swarm_interfaces/msg/robot_state.hpp>
#include <swarm_interfaces/msg/task.hpp>
#include <swarm_interfaces/msg/task_progress.hpp>
#include <swarm_interfaces/msg/task_result.hpp>
#include <swarm_interfaces/msg/teammates.hpp>
#include <swarm_interfaces/srv/manual_override.hpp>
#include <yaml-cpp/yaml.h>

#include "uav_px4_bt/skeleton/bt_nodes.hpp"
#include "uav_px4_bt/skeleton/external_task.hpp"
#include "uav_px4_bt/skeleton/step_leaves.hpp"

namespace
{
std::atomic<bool> g_shutdown{false};
void onSignal(int) {g_shutdown = true;}

std::string envOr(const char * name, const std::string & fallback)
{
  const char * v = std::getenv(name);
  return v && *v ? v : fallback;
}
}  // namespace

namespace uav_px4_bt
{

using SwarmTask = swarm_interfaces::msg::Task;
using ManualOverride = swarm_interfaces::srv::ManualOverride;
using RobotStateMsg = swarm_interfaces::msg::RobotState;
using ExecuteStepAction = swarm_interfaces::action::ExecuteStep;
using task_manager::g_ctx;
using task_manager::Waypoint;

static_assert(task_manager::reason::PERMANENT == swarm_interfaces::msg::TaskResult::PERMANENT &&
  task_manager::reason::TRANSIENT == swarm_interfaces::msg::TaskResult::TRANSIENT &&
  task_manager::reason::PREEMPTED == swarm_interfaces::msg::TaskResult::PREEMPTED &&
  task_manager::reason::STOPPED == swarm_interfaces::msg::TaskResult::STOPPED,
  "external_task.hpp reason:: must match swarm_interfaces/msg/TaskResult.msg");
static_assert(phase::EN_ROUTE == swarm_interfaces::msg::TaskProgress::PHASE_EN_ROUTE &&
  phase::ARRIVED == swarm_interfaces::msg::TaskProgress::PHASE_ARRIVED &&
  phase::EXECUTING == swarm_interfaces::msg::TaskProgress::PHASE_EXECUTING &&
  phase::BLOCKED == swarm_interfaces::msg::TaskProgress::PHASE_BLOCKED &&
  phase::ARRIVED_WAITING == swarm_interfaces::msg::TaskProgress::PHASE_ARRIVED_WAITING,
  "step_leaves.hpp phase:: must match swarm_interfaces/msg/TaskProgress.msg");

// ExecuteStep 的 ROS 實作：Action client（/<ns>/execute_step）、teammates 的 gate、task_progress
class RosStepPort : public StepPort
{
public:
  using GoalHandle = rclcpp_action::ClientGoalHandle<ExecuteStepAction>;

  RosStepPort(rclcpp::Node & node, const std::string & ns)
  {
    client_ = rclcpp_action::create_client<ExecuteStepAction>(&node, "/" + ns + "/execute_step");
    progress_pub_ = node.create_publisher<swarm_interfaces::msg::TaskProgress>("/" + ns + "/task_progress",
        rclcpp::QoS(10).reliable());
    teammates_sub_ = node.create_subscription<swarm_interfaces::msg::Teammates>("/" + ns + "/teammates",
        rclcpp::QoS(1).reliable().transient_local(),
        [this](swarm_interfaces::msg::Teammates::SharedPtr m) {teammates_ = *m;});
  }

  // current_task 換了：記下 revision、角色組（gate 用），里程碑重新累積
  void setTask(std::uint64_t task_id, std::uint16_t revision, std::uint64_t group_id)
  {
    if (task_id != task_id_) {
      milestones_.clear();
      step_in_hand_ = 0;
    }
    task_id_ = task_id;
    revision_ = revision;
    group_id_ = group_id;
  }
  std::uint32_t stepInHand(std::uint64_t task_id) const {return task_id == task_id_ ? step_in_hand_ : 0;}
  bool busy() const {return !inflight_.empty();}

  std::uint64_t send(const StepRequest & req) override
  {
    if (!client_->action_server_is_ready()) {
      return 0;
    }
    const std::uint64_t token = ++next_token_;
    if (req.task_id != 0 && req.task_id == task_id_) {
      step_in_hand_ = req.step_index;
    }
    ExecuteStepAction::Goal g;
    g.task_id = req.task_id;
    g.revision = req.revision;
    g.step_id = req.step_index;
    g.action = req.action;
    g.object = req.object;
    g.location_json = req.location_json;
    g.params_json = req.params_json;
    rclcpp_action::Client<ExecuteStepAction>::SendGoalOptions opt;
    opt.goal_response_callback = [this, token](GoalHandle::SharedPtr h) {
        if (!h) {
          inflight_.erase(token);
          if (!ignored_.erase(token)) {
            replies_[token] = StepReply{1, "E_COMM", "uav_adapter 拒絕 goal", "[]"};
          }
          return;
        }
        handles_[token] = h;
        if (ignored_.count(token)) {
          client_->async_cancel_goal(h);   // 還沒被接受前就要取消了
        }
      };
    opt.result_callback = [this, token](const GoalHandle::WrappedResult & r) {
        inflight_.erase(token);
        handles_.erase(token);
        if (ignored_.erase(token)) {
          return;
        }
        StepReply rep;
        if (r.result) {
          rep.status = r.result->status;
          rep.failure_code = r.result->failure_code;
          rep.detail = r.result->detail;
          rep.findings_json = r.result->findings_json;
        } else {
          rep.status = 1;
          rep.failure_code = "E_COMM";
          rep.detail = "uav_adapter 沒有回結果";
        }
        replies_[token] = rep;
      };
    inflight_.insert(token);
    client_->async_send_goal(g, opt);
    return token;
  }

  void cancel(std::uint64_t token) override
  {
    if (!inflight_.count(token)) {
      replies_.erase(token);
      return;
    }
    ignored_.insert(token);
    if (const auto it = handles_.find(token); it != handles_.end()) {
      client_->async_cancel_goal(it->second);
    }
  }

  std::optional<StepReply> poll(std::uint64_t token) override
  {
    const auto it = replies_.find(token);
    if (it == replies_.end()) {
      return std::nullopt;
    }
    StepReply r = it->second;
    replies_.erase(it);
    return r;
  }

  GateState gate(std::uint64_t task_id, std::uint32_t step, bool & sync, std::string & waiting) override
  {
    if (task_id != task_id_) {
      return GateState::OPEN;
    }
    step_in_hand_ = step;   // 停在 gate 的這一步也算手上的（改版時從這裡重做）
    if (group_id_ == 0) {
      return GateState::OPEN;   // 單獨的任務沒有 gate
    }
    if (teammates_.task_id != task_id) {
      waiting = "還沒收到這個任務的 teammates";
      return GateState::WAITING;
    }
    for (const auto & g : teammates_.gates) {
      if (static_cast<std::uint32_t>(g.step_index) != step) {
        continue;
      }
      sync = !g.sync.empty();
      for (std::size_t i = 0; i < g.waiting_for.size(); ++i) {
        waiting += (i ? "、" : "") + g.waiting_for[i];
      }
      return static_cast<GateState>(g.state);
    }
    return GateState::OPEN;   // 沒列 = 這一步不用等
  }

  void progress(std::uint64_t task_id, std::uint8_t phase, std::uint32_t step, const std::string & milestone) override
  {
    if (task_id != task_id_) {
      return;
    }
    auto has = [&](const char * m) {return std::find(milestones_.begin(), milestones_.end(), m) != milestones_.end();};
    if (!milestone.empty() && !has(milestone.c_str())) {
      if (milestone == "started" && !has("arrived")) {
        milestones_.push_back("arrived");   // 第一步不是 go_to：就地開始，也算到場
      }
      milestones_.push_back(milestone);
    }
    swarm_interfaces::msg::TaskProgress m;
    m.task_id = task_id;
    m.revision = revision_;
    m.phase = phase;
    m.step_index = static_cast<std::uint8_t>(std::min<std::uint32_t>(step, 254));
    m.milestones = milestones_;
    progress_pub_->publish(m);
  }

private:
  rclcpp_action::Client<ExecuteStepAction>::SharedPtr client_;
  rclcpp::Publisher<swarm_interfaces::msg::TaskProgress>::SharedPtr progress_pub_;
  rclcpp::Subscription<swarm_interfaces::msg::Teammates>::SharedPtr teammates_sub_;
  swarm_interfaces::msg::Teammates teammates_;
  std::uint64_t task_id_{0};
  std::uint16_t revision_{0};
  std::uint64_t group_id_{0};
  std::uint32_t step_in_hand_{0};
  std::vector<std::string> milestones_;
  std::uint64_t next_token_{0};
  std::set<std::uint64_t> inflight_;
  std::set<std::uint64_t> ignored_;
  std::map<std::uint64_t, GoalHandle::SharedPtr> handles_;
  std::map<std::uint64_t, StepReply> replies_;
};

class UavTaskManagerNode : public rclcpp::Node
{
public:
  UavTaskManagerNode()
  : Node("uav_task_manager")
  {
    const int agent_id = declare_parameter<int>("agent_id", std::stoi(envOr("UAV_ID", "1")));
    ns_ = declare_parameter<std::string>("ns", envOr("UAV_NS", "uav" + std::to_string(agent_id)));
    tick_period_ = declare_parameter<int>("tick_period_ms", 50);   // 20 Hz：哨兵最壞延遲一個週期（spec §3.1）
    bt_file_ = declare_parameter<std::string>("bt_file",
        ament_index_cpp::get_package_share_directory("uav_px4_bt") + "/trees/uav_mission.xml");
    const double mission_timeout = declare_parameter<double>("mission_timeout", 0.0);   // 0 = 骨架預設 1800 s
    log_transitions_ = declare_parameter<bool>("log_transitions", false);
    mode_period_ = declare_parameter<double>("mode_period", 0.5);   // bt_mode 平常多久送一次（s）
    // adapter 的 platform_state 每 1 s 一次：這麼久沒收到當成 adapter 不在（mode MANUAL、不接任務）
    platform_timeout_ = declare_parameter<double>("platform_state_timeout", 3.0);
    const std::string emergency_topic = declare_parameter<std::string>("emergency_topic", "/" + ns_ + "/emergency_stop");
    const std::string mode_topic = declare_parameter<std::string>("bt_mode_topic", "/" + ns_ + "/bt_mode");
    if (mission_timeout > 0.0) {
      mission_timeout_ = mission_timeout;
    }

    port_ = std::make_unique<RosStepPort>(*this, ns_);
    task_manager::registerAll(factory_);
    registerStepLeaves(factory_);

    result_pub_ = create_publisher<swarm_interfaces::msg::TaskResult>("/" + ns_ + "/task_result", rclcpp::QoS(10).reliable());
    g_ctx.task_result_pub = [this](uint64_t id, bool ok, const std::string & detail) {publishResult(id, ok, detail);};
    manual_srv_ = create_service<ManualOverride>("/" + ns_ + "/manual_override",
        [this](const std::shared_ptr<ManualOverride::Request> q, std::shared_ptr<ManualOverride::Response> r) {
          onManualOverride(*q, *r);
        });
    current_task_sub_ = create_subscription<SwarmTask>("/" + ns_ + "/current_task",
        rclcpp::QoS(1).reliable().transient_local(),
        [this](SwarmTask::SharedPtr m) {onCurrentTask(*m);});
    platform_sub_ = create_subscription<std_msgs::msg::String>("/" + ns_ + "/platform_state",
        rclcpp::QoS(1).reliable().transient_local(),
        [this](std_msgs::msg::String::SharedPtr m) {onPlatformState(m->data);});
    emergency_sub_ = create_subscription<std_msgs::msg::Bool>(emergency_topic, 10,
        [this](std_msgs::msg::Bool::SharedPtr m) {
          if (m->data != g_ctx.emergency) {
            RCLCPP_WARN(get_logger(), "緊急停止：%s", m->data ? "TRUE" : "FALSE");
          }
          g_ctx.emergency = m->data;
        });

    mode_pub_ = create_publisher<std_msgs::msg::UInt8>(mode_topic, rclcpp::QoS(1).reliable());
    timer_ = create_wall_timer(std::chrono::milliseconds(tick_period_), [this]() {onTick();});
    RCLCPP_INFO(get_logger(), "uav%d：樹 %s；每一步交給 /%s/execute_step（uav_adapter）", agent_id, bt_file_.c_str(),
      ns_.c_str());
  }

  // 黑板和樹建一次、用到關機（spec 3.1）。XML 壞了樹是空的、節點待命，收到任務時再試
  bool buildTree()
  {
    auto bb = BT::Blackboard::create();
    waypoints_ = std::make_shared<std::deque<Waypoint>>();
    bb->set("waypoints", waypoints_);
    bb->set("current_task_id", uint64_t{0});   // 哨兵的兩個 key（spec §3.3）
    bb->set("active_task_id", uint64_t{0});
    bb->set<StepPort *>("step_port", port_.get());
    try {
      tree_ = std::make_unique<BT::Tree>(factory_.createTreeFromFile(bt_file_, bb));
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "建不了行為樹 %s：%s", bt_file_.c_str(), e.what());
      return false;
    }
    if (log_transitions_) {
      cout_logger_ = std::make_unique<BT::StdCoutLogger>(*tree_);
    }
    return true;
  }

private:
  // ── adapter 的平台狀態 ─────────────────────────────────────────────────

  void onPlatformState(const std::string & json)
  {
    try {
      const YAML::Node n = YAML::Load(json);
      plat_state_ = n["state"] ? n["state"].as<std::string>() : "";
      plat_code_ = n["failure_code"] ? n["failure_code"].as<std::string>() : "";
      plat_detail_ = n["detail"] ? n["detail"].as<std::string>() : "";
      plat_seen_ = now().seconds();
    } catch (const YAML::Exception & e) {
      RCLCPP_WARN(get_logger(), "platform_state 讀不了：%s", e.what());
    }
  }

  bool platformFresh() {return plat_seen_ > 0.0 && now().seconds() - plat_seen_ <= platform_timeout_;}
  // 能不能接任務：adapter 在、不是 EMERGENCY（停在地上也可以，要飛的步驟 adapter 自動起飛）
  bool platformUsable() {return platformFresh() && plat_state_ != "EMERGENCY";}

  // 不能接任務的原因（task_result 的 detail；開頭是失敗碼時 cbba_node 照它排除）
  std::string platformReason()
  {
    if (!platformFresh()) {
      return "E_COMM uav_adapter 沒有回報平台狀態";
    }
    if (plat_detail_ == "PREEMPTED_BY_MANUAL") {
      return "PREEMPTED_BY_MANUAL";   // 被人接管：照狗（PREEMPTED，5 s 不接）
    }
    return (plat_code_.empty() ? std::string("E_SAFETY_STOP") : plat_code_) + " " + plat_detail_;
  }

  // ── tick ───────────────────────────────────────────────────────────────

  void onTick()
  {
    if (g_shutdown) {   // Ctrl-C／SIGTERM：先停任務（交還 CBBA）再關
      if (running_) {
        RCLCPP_WARN(get_logger(), "收到關機訊號，任務進行中 → 先停");
        abortNow("SHUTDOWN");
      }
      std_msgs::msg::UInt8 m;   // 不用等 bridge 逾時
      m.data = RobotStateMsg::MANUAL;
      mode_pub_->publish(m);
      rclcpp::shutdown();
      return;
    }
    // adapter 不能用了（EMERGENCY、不見了）：步驟執行中由 adapter 的結果交還（失敗碼更準）；在 gate 等待等沒有 goal 時這裡交還
    const bool usable = platformUsable();
    if (!usable && running_ && !port_->busy()) {
      abortNow(platformReason());
    }
    holdForEmergency();
    if (usable) {
      tickMission();
    }
    publishMode();
  }

  // 急停：樹 halt 之後 adapter 沒有 goal 會照常待命（飛回起降點）；改成下一個很長的 wait，原地懸停到解除
  void holdForEmergency()
  {
    if (g_ctx.emergency && !running_ && estop_token_ == 0 && platformUsable()) {
      StepRequest r;
      r.action = "wait";
      r.params_json = "{\"duration_s\":86400}";
      estop_token_ = port_->send(r);
      if (estop_token_ != 0) {
        RCLCPP_WARN(get_logger(), "急停：原地懸停（adapter wait）");
      }
    } else if (!g_ctx.emergency && estop_token_ != 0) {
      port_->cancel(estop_token_);
      estop_token_ = 0;
      RCLCPP_INFO(get_logger(), "急停解除：交還 adapter 待命");
    }
  }

  // 給 px4_state_bridge 填 robot_state.mode（照機器狗端：BT 決定能不能接任務）
  void publishMode()
  {
    const std::uint8_t mode = g_ctx.emergency ? RobotStateMsg::ESTOP :
      g_ctx.manual_active || !platformUsable() ? RobotStateMsg::MANUAL : RobotStateMsg::AUTO;
    const double t = now().seconds();
    if (mode == mode_ && t - mode_sent_ < mode_period_) {
      return;
    }
    if (mode != mode_) {
      static const char * const kNames[] = {"AUTO", "MANUAL", "ESTOP"};
      RCLCPP_INFO(get_logger(), "mode → %s（平台 %s）", mode < 3 ? kNames[mode] : "?",
        platformFresh() ? plat_state_.c_str() : "沒有回報");
    }
    mode_ = mode;
    mode_sent_ = t;
    std_msgs::msg::UInt8 m;
    m.data = mode;
    mode_pub_->publish(m);
  }

  // 伯宇 onTick 的任務部分
  void tickMission()
  {
    if (!running_) {
      if (!tree_ || waypoints_->empty()) {
        return;
      }
      beginExternalRun();   // 待命中來了外部點：這個佇列就是這次的任務
    }
    ++g_ctx.tick;
    const auto st = task_manager::tickOrAbort(*tree_);
    const double elapsed = (now() - mission_start_).seconds();

    // 新的外部任務來時哨兵 FAILURE 一次：下面的子樹 halt，下一拍樹照常（spec §3.4.1）
    const bool sentinel = st == BT::NodeStatus::FAILURE && !g_ctx.emergency && g_ctx.end_reason != "INTERNAL_ERROR";
    if (st != BT::NodeStatus::RUNNING && !sentinel) {
      if (g_ctx.end_reason == "INTERNAL_ERROR") {
      } else if (st == BT::NodeStatus::SUCCESS && !g_ctx.aborted) {
        g_ctx.end_reason = "COMPLETED";
      } else if (g_ctx.emergency) {
        g_ctx.end_reason = "EMERGENCY";
      } else {
        g_ctx.end_reason = "POLICY_ABORT";
      }
      if (g_ctx.end_reason != "COMPLETED" && g_ctx.abort_waypoint.empty()) {
        g_ctx.abort_waypoint = g_ctx.current_waypoint;
      }
      finish();   // in_hand_ 還是上一拍的：執行中的點帶著原因交還
      return;
    }
    in_hand_ = task_manager::waypointInHand(*tree_);
    if (elapsed > g_ctx.mission_timeout) {
      abortNow("MISSION_TIMEOUT");
    }
  }

  void beginExternalRun()
  {
    g_ctx.reset();
    if (mission_timeout_) {
      g_ctx.mission_timeout = *mission_timeout_;
    }
    mission_start_ = now();
    running_ = true;
    RCLCPP_INFO(get_logger(), "▶ 外部任務插隊，閒置中開跑：%s", waypoints_->front().id.c_str());
  }

  // ── CBBA（spec §3.4.3–3.4.5）───────────────────────────────────────────

  // 上一拍結束時手上的點：callback 在兩拍之間執行，finish() 要的是 halt 之前的狀態
  const Waypoint * activeWaypoint(Waypoint & buf)
  {
    if (!in_hand_) {
      return nullptr;
    }
    buf = *in_hand_;
    return &buf;
  }

  // callback 寫了 {current_task_id}：立刻 tick 一次，halt 不等計時器（spec §3.7 的 t0 從這裡開始），計時器重新起算
  void kick()
  {
    g_ctx.preempt_t0 = std::chrono::steady_clock::now();
    onTick();
    timer_->reset();
  }

  void publishResult(std::uint64_t id, bool ok, const std::string & detail)
  {
    swarm_interfaces::msg::TaskResult m;
    m.task_id = id;
    m.success = ok;
    m.detail = detail;
    m.reason = task_manager::failureReason(ok, detail);
    if (!ok) {
      m.failure_code = failureCodeOf(detail);   // 有失敗碼時 cbba_node 照它決定排除，reason 不看
    }
    result_pub_->publish(m);
  }

  // callback A：/<ns>/current_task（spec §3.4.5）
  void onCurrentTask(const SwarmTask & t)
  {
    if (!tree_ && !buildTree()) {
      return;
    }
    auto bb = tree_->rootBlackboard();
    uint64_t cur = bb->get<uint64_t>("current_task_id");
    Waypoint buf;
    const Waypoint * active = activeWaypoint(buf);
    if (t.task_id == 0) {   // 取消
      const bool was_running = active && task_manager::hasPrefix(active->id, "cbba_");
      if (task_manager::cancelExternal(*waypoints_, active, "cbba_", cur)) {
        bb->set("current_task_id", cur);
        RCLCPP_INFO(get_logger(), "CBBA 取消任務 → %s", was_running ? "哨兵下一拍 halt" : "從佇列移除");
        kick();
      } else {
        RCLCPP_INFO(get_logger(), "CBBA 取消任務：手上沒有 CBBA 任務，忽略");
      }
      return;
    }
    if (t.task_id == cur) {   // 重送／transient_local 重播；新 revision = 任務內容改了
      if (t.task_id == last_task_.task_id && t.revision > last_task_.revision) {
        revise(t, active, cur);
      }
      return;
    }
    const auto id = static_cast<unsigned long long>(t.task_id);
    if (g_ctx.emergency) {
      g_ctx.task_result_pub(t.task_id, false, "EMERGENCY");
      RCLCPP_WARN(get_logger(), "急停中收到 CBBA 任務 %llx → 回 EMERGENCY 交還", id);
      return;
    }
    if (g_ctx.manual_active) {   // 人工指派中：照伯宇的 BT 忽略（mode MANUAL 送到之前派下來的；CBBA 收到 MANUAL 會撤回）
      RCLCPP_WARN(get_logger(), "人工指派中，忽略 CBBA 任務 %llx", id);
      return;
    }
    if (!platformUsable()) {
      const std::string why = platformReason();
      g_ctx.task_result_pub(t.task_id, false, why);
      RCLCPP_WARN(get_logger(), "平台不能用（%s）時收到 CBBA 任務 %llx → 交還", why.c_str(), id);
      return;
    }
    std::string err;
    const auto wp = makeSpecWaypoint("cbba_", t.task_id, t.revision, t.spec, 0, t.position.x, t.position.y, t.position.z, err);
    if (!wp) {   // 舊型任務（spec 空）、spec 壞了：這台永遠做不了（PERMANENT，同狗的 BAD_SPEC）
      g_ctx.task_result_pub(t.task_id, false, "E_PRECONDITION BAD_SPEC: " + err);
      RCLCPP_WARN(get_logger(), "CBBA 任務 %llx 做不了：%s → 交還（E_PRECONDITION）", id, err.c_str());
      return;
    }
    // 手上另一個 cbba 點直接換掉：CBBA 知道
    task_manager::insertExternal(*waypoints_, active, *wp, t.task_id, cur);
    bb->set("current_task_id", cur);
    last_task_ = t;
    port_->setTask(t.task_id, t.revision, t.group_id);
    RCLCPP_INFO(get_logger(), "%s → 插隊  %zu 步、revision %u%s", wp->id.c_str(), wp->tasks.size() - 1, static_cast<unsigned>(t.revision),
      t.group_id ? "（角色組：每一步照 teammates 的 gate）" : "");
    kick();
  }

  // 同 task_id、新 revision（閘道改版：位置、steps 換了）：從手上那一步起照新的 steps 重做，前面做完的不重做。
  // 手上的點換成新的；active_task_id 歸零讓哨兵 FAILURE 一次 → halt 舊的那一步（取消 adapter 的 goal）
  void revise(const SwarmTask & t, const Waypoint * active, uint64_t cur)
  {
    const std::uint32_t from = port_->stepInHand(t.task_id);
    std::string err;
    const auto wp = makeSpecWaypoint("cbba_", t.task_id, t.revision, t.spec, from, t.position.x, t.position.y, t.position.z, err);
    last_task_.revision = t.revision;
    port_->setTask(t.task_id, t.revision, t.group_id);
    if (!wp) {
      RCLCPP_WARN(get_logger(), "%llx 的 revision %u 讀不了（%s），照舊版做", static_cast<unsigned long long>(t.task_id),
        static_cast<unsigned>(t.revision), err.c_str());
      return;
    }
    auto bb = tree_->rootBlackboard();
    task_manager::insertExternal(*waypoints_, active, *wp, t.task_id, cur);
    bb->set("current_task_id", cur);
    bb->set("active_task_id", uint64_t{0});
    last_task_ = t;
    RCLCPP_INFO(get_logger(), "%s 改版 → revision %u，從第 %u 步照新的 steps 做", wp->id.c_str(),
      static_cast<unsigned>(t.revision), static_cast<unsigned>(from));
    kick();
  }

  // 人工指派（spec §3.4.6，照伯宇 task_manager_node 的 onManualOverride）：地面站指定這台去某點懸停
  void onManualOverride(const ManualOverride::Request & q, ManualOverride::Response & r)
  {
    if (!tree_ && !buildTree()) {
      r.accepted = false;
      r.message = "行為樹沒建起來";
      return;
    }
    if (g_ctx.emergency) {
      r.accepted = false;
      r.message = "急停中";
      return;
    }
    auto bb = tree_->rootBlackboard();
    uint64_t cur = bb->get<uint64_t>("current_task_id");
    Waypoint buf;
    const Waypoint * active = activeWaypoint(buf);
    if (q.clear) {
      const bool was = g_ctx.manual_active;
      g_ctx.manual_active = false;
      if (task_manager::cancelExternal(*waypoints_, active, "manual_", cur)) {
        bb->set("current_task_id", cur);
        kick();
      }
      r.accepted = true;
      r.message = was ? "人工指派解除" : "沒有在人工指派";
      RCLCPP_INFO(get_logger(), "地面站：%s → mode AUTO", r.message.c_str());
      return;
    }
    if (!platformUsable()) {
      r.accepted = false;
      r.message = "平台不能用（" + platformReason() + "）";
      return;
    }
    if (q.task.task_id == 0) {
      r.accepted = false;
      r.message = "task_id 不可為 0（0 是取消）";
      return;
    }
    if (task_manager::isResend(*waypoints_, active, "manual_", q.task.task_id, cur)) {
      r.accepted = true;
      r.message = "已在做 manual_" + std::to_string(q.task.task_id);
      return;
    }
    const std::string cbba = task_manager::externalInHand(*waypoints_, active, "cbba_", cur);
    if (!cbba.empty()) {   // 手上的 CBBA 點交還（PREEMPTED：5 s 不接、不算失敗次數）
      g_ctx.task_result_pub(task_manager::externalTaskId(cbba), false, "PREEMPTED_BY_MANUAL");
      RCLCPP_WARN(get_logger(), "地面站指派：%s 交還 CBBA（PREEMPTED_BY_MANUAL）", cbba.c_str());
    }
    g_ctx.manual_active = true;
    const Waypoint wp = makeManualWaypoint(q.task.task_id, q.task.position.x, q.task.position.y,
        std::max(0.0f, q.task.duration_sec));
    task_manager::insertExternal(*waypoints_, active, wp, q.task.task_id, cur);
    bb->set("current_task_id", cur);
    RCLCPP_INFO(get_logger(), "地面站指派：%s → 去 (%.2f, %.2f)、停留 %.1f s，mode MANUAL（不參與 CBBA）", wp.id.c_str(),
      q.task.position.x, q.task.position.y, q.task.duration_sec);
    r.accepted = true;
    r.message = "接管：" + wp.id;
    kick();   // 立刻 tick：哨兵 halt 手上的點、mode MANUAL 馬上送出
  }

  // 任務結束（spec §3.4.1 abortNow）：手上還沒回報的 cbba 點帶著原因交還，哨兵的 key 歸零
  void releaseExternal(const std::string & detail)
  {
    if (!tree_) {
      return;
    }
    auto bb = tree_->rootBlackboard();
    // 兩個 id 都是 0 = ReportTaskResult／HandleStepFailure 已經回報過這個點，{wp} 只是殘值
    if (bb->get<uint64_t>("current_task_id") == 0 && bb->get<uint64_t>("active_task_id") == 0) {
      g_ctx.manual_active = false;
      return;
    }
    Waypoint buf;
    const Waypoint * active = activeWaypoint(buf);
    const std::string cbba = task_manager::externalInHand(*waypoints_, active, "cbba_",
        bb->get<uint64_t>("current_task_id"));
    if (!cbba.empty()) {
      g_ctx.task_result_pub(task_manager::externalTaskId(cbba), false, detail);
      RCLCPP_WARN(get_logger(), "任務結束，%s 交還 CBBA：%s", cbba.c_str(), detail.c_str());
    }
    g_ctx.manual_active = false;
    bb->set("current_task_id", uint64_t{0});
    bb->set("active_task_id", uint64_t{0});
  }

  // 從外面停掉執行中的任務：halt（取消 adapter 的 goal），再照一般流程回報
  void abortNow(const std::string & reason)
  {
    // 不是哨兵換任務：清掉 kick 留下的中斷延遲起點
    g_ctx.preempt_t0.reset();
    tree_->haltTree();
    g_ctx.end_reason = reason;
    if (g_ctx.abort_waypoint.empty()) {
      g_ctx.abort_waypoint = g_ctx.current_waypoint;
    }
    finish();
  }

  void finish()
  {
    task_manager::printReport();
    RCLCPP_INFO(get_logger(), "■ 任務結束：%s（%d ticks）", g_ctx.end_reason.c_str(), g_ctx.tick);
    running_ = false;
    releaseExternal(g_ctx.end_reason);
    waypoints_->clear();   // 中止後留下的點不能在下次開跑時執行；樹本身留著
    in_hand_.reset();
    RCLCPP_INFO(get_logger(), "待命中 — 等 CBBA 的下一個任務（adapter 待命）");
  }

  std::string ns_;
  int tick_period_{50};
  std::string bt_file_;
  bool log_transitions_{false};
  double mode_period_{0.5};
  double platform_timeout_{3.0};
  std::uint8_t mode_{255};   // 上一次送的 bt_mode（255 = 還沒送過）
  double mode_sent_{0.0};
  std::optional<double> mission_timeout_;

  std::string plat_state_;
  std::string plat_code_;
  std::string plat_detail_;
  double plat_seen_{0.0};
  std::uint64_t estop_token_{0};
  SwarmTask last_task_;

  std::unique_ptr<RosStepPort> port_;
  rclcpp::Subscription<SwarmTask>::SharedPtr current_task_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr platform_sub_;
  rclcpp::Service<ManualOverride>::SharedPtr manual_srv_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr emergency_sub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr mode_pub_;
  rclcpp::Publisher<swarm_interfaces::msg::TaskResult>::SharedPtr result_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  bool running_{false};
  std::optional<Waypoint> in_hand_;   // 上一拍結束時正在做的點（見 activeWaypoint）
  rclcpp::Time mission_start_;
  BT::BehaviorTreeFactory factory_;
  std::unique_ptr<BT::Tree> tree_;
  std::shared_ptr<std::deque<Waypoint>> waypoints_ = std::make_shared<std::deque<Waypoint>>();
  std::unique_ptr<BT::StdCoutLogger> cout_logger_;
};

}  // namespace uav_px4_bt

int main(int argc, char ** argv)
{
  // 自己處理訊號：設旗標，onTick 先 halt 樹、交還任務再關
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);
  try {
    auto node = std::make_shared<uav_px4_bt::UavTaskManagerNode>();
    node->buildTree();
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("uav_task_manager"), "啟動失敗：%s", e.what());
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
