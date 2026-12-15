// 無人機的 uav_adapter（2026-11-26，2-1b M1 第二步；架構見 include/uav_px4_bt/step_executor.hpp 開頭）
//
// 接管 PX4：起飛、降落、避碰（CBF、路權、VO）、待命（飛回起降點上空）、低電量返航、被接管都在這裡（Px4Platform＋UavFlight＋
// UavContext，和正式 BT 同一套）。對外只提供一個標準 Action：
//   /<ns>/execute_step（swarm_interfaces/ExecuteStep）  BT 的 ExecuteSteps 依序呼叫；同時只執行一個 goal，新的 goal 取代舊的
//                                                     （舊的結果 CANCELED、detail「被新的 goal 取代」）；可以取消
//   /<ns>/detection（swarm_interfaces/Detection）      飛行途中、待命時看到的火（apriltag_fire，看得到就每 detection_period
//                                                     送一次，track_id 0：靠位置關聯），cbba_node 轉給閘道
//   /<ns>/patrol_goal（std_msgs/String，JSON，BT → 這裡）巡邏點預約（2026-11-27）：{"point": 點名, "hold_s": 秒}，point 空 = 取消；
//                                                     放進位置廣播（flight_beacon 版本 2）讓別台知道
//   /<ns>/patrol_reservations（std_msgs/String，JSON）  別台還沒到期的預約 [{"agent", "point_id", "remain_s"}]，每 0.5 s
//   /<ns>/platform_state（std_msgs/String，JSON）       平台狀態（2026-11-26，第二步）：BT 沒有 goal 時也要知道能不能出價
//                                                     （LANDED、AIRBORNE → AUTO；EMERGENCY → MANUAL）、手上的任務要不要交還。
//                                                     {"state", "failure_code", "detail", "phase", "busy"}；變化時立刻、
//                                                     否則每 platform_state_period（1 s）；transient_local
// 和 uav_task_manager_node（舊的正式 BT）**不能同時跑**：兩個都會送 PX4 的 setpoint。
// location_json 只收座標（{"x", "y"[, "z"]} 或 {"frame": "map", ...}）：閘道的展開器已經把觀察點、設備、區域換成座標；
// return_to_dock 的 {"dock": id} 收下不用（回第一次起飛的位置）。
// patrol（2026-11-27）：params.waypoints（[[x, y], …] 或 [{x, y}, …]）或 params.area（zones_file 裡區域的頂點，同假 adapter）；
// track：object "agent:<機號>" 跟一台鄰機（/<ns>/agent_presence，本機 cbba_node 要開 publish_agent_presence），
// 其他 object 跟機上相機的偵測（/<ns>/detection 裡 label 同類別的，2026-12-02 M3），一直沒看到時跟 location（目標最後出現的位置）
// 參數 track_assoc_radius（8 m）、track_sighting_age（1 s）；接手（2026-12-02，M3 第 4 項）track_handover_radius（4 m）、
// track_confirm_s（1 s）、track_ambiguity_m（1.5 m）、track_resume_s（3 s：改版時取消後又送同一步，追蹤狀態沿用）
//
// 參數：Px4Platform 的（agent_id、px4_ns、ns、altitude、spawn_enu…）、CBF／運動平滑（Px4Platform::declareConfig）、
//   tick_period_ms（50）、min_battery（20）、return_home_delay（2；待命這麼久飛回起降點上空，負值 = 原地）、
//   takeoff_on_start（true：開機就起飛到巡檢高度，和舊 BT 一樣；false：停在地上，第一個要飛的步驟才起飛）、
//   inspect_duration（5）、wait_duration（5）、timeout_margin（30）、fire_tag（101；0 = 不看火）、feedback_period（0.5 s）、
//   zones_file（patrol 的 area、禁飛區〔no_entry 含 uav，2026-12-08：所有移動都繞開〕；預設環境變數 CBBA_SITE_DIR/zones.geojson）、
//   nofly_clearance（1 m：繞行的角落、目標在禁飛區裡時停的點離邊線多遠）、battery_return_offboard（true：低電量自己飛回起降點
//   上空再降落；false：PX4 RTL）、track_lost_s（5）、
//   occupancy_map（室內的牆，2026-12-13：Nav2 格式的 map.yaml；預設 CBBA_SITE_DIR/map.yaml，沒有這個檔＝不用）、
//   grid_clearance（0.5 m：牆往外加寬多少不能飛）、
//   platform_state_period（1 s）、detection_period（0.5 s：看得到的火多久再送一次 Detection）
#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/string.hpp>
#include <swarm_interfaces/action/execute_step.hpp>
#include <swarm_interfaces/msg/agent_presences.hpp>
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
    sc.detection_period = declare_parameter<double>("detection_period", sc.detection_period);
    sc.track_lost_s = declare_parameter<double>("track_lost_s", sc.track_lost_s);
    sc.track_assoc_radius = declare_parameter<double>("track_assoc_radius", sc.track_assoc_radius);
    sc.track_sighting_age = declare_parameter<double>("track_sighting_age", sc.track_sighting_age);
    sc.track_handover_radius = declare_parameter<double>("track_handover_radius", sc.track_handover_radius);
    sc.track_confirm_s = declare_parameter<double>("track_confirm_s", sc.track_confirm_s);
    sc.track_ambiguity_m = declare_parameter<double>("track_ambiguity_m", sc.track_ambiguity_m);
    sc.track_resume_s = declare_parameter<double>("track_resume_s", sc.track_resume_s);
    const char * site = std::getenv("CBBA_SITE_DIR");
    loadZones(declare_parameter<std::string>("zones_file", site && *site ? std::string(site) + "/zones.geojson" : ""));
    const UavContextConfig cfg = Px4Platform::declareConfig(*this);
    sc.fire_dedup_radius = cfg.fire_dedup_radius;
    platform_ = std::make_unique<Px4Platform>(*this);
    ctx_ = std::make_unique<UavContext>(*platform_, cfg);
    // 禁飛區（2026-12-08）：zones_file 裡 no_entry 含 uav 的區域，所有移動都繞開（nofly.hpp）
    const double nofly_clearance = declare_parameter<double>("nofly_clearance", 1.0);
    ctx_->nofly.setZones(nofly_, nofly_clearance);
    if (!nofly_.empty()) {
      std::string ids;
      for (const auto & b : nofly_) {
        ids += (ids.empty() ? "" : "、") + b.id;
      }
      RCLCPP_INFO(get_logger(), "禁飛區 %zu 個（%s）：路上繞開、目標在裡面時停在邊線外 %.1f m", nofly_.size(), ids.c_str(),
        nofly_clearance);
    }
    // 室內的牆（2026-12-13，8F）：和狗的 Nav2 同一張地圖，路上用格子地圖繞行（grid_router.hpp），禁飛區也畫進去
    loadOccupancy(declare_parameter<std::string>("occupancy_map", site && *site ? std::string(site) + "/map.yaml" : ""),
      declare_parameter<double>("grid_clearance", 0.5));
    flight_ = std::make_unique<UavFlight>(*ctx_, platform_->altitude(), min_battery, return_home_delay);
    flight_->setStayLanded(!takeoff_on_start);
    // 低電量返航（2026-12-09）：自己維持巡檢高度飛回起降點（避碰、禁飛區繞行）再降落；false = 交給 PX4 的 RTL（爬到 30 m、直線）
    flight_->setOffboardReturn(declare_parameter<bool>("battery_return_offboard", true));
    executor_ = std::make_unique<UavStepExecutor>(*ctx_, *flight_, sc);
    executor_->setTargetProvider([this](std::uint16_t id) -> std::optional<Vec3> {
        const auto it = presence_.find(id);
        if (it == presence_.end() || now().seconds() - it->second.second > 2.0) {
          return std::nullopt;
        }
        return it->second.first;
      });

    const std::string ns = "/" + platform_->ns();
    detection_pub_ = create_publisher<swarm_interfaces::msg::Detection>(ns + "/detection", rclcpp::QoS(50).reliable());
    state_pub_ = create_publisher<std_msgs::msg::String>(ns + "/platform_state",
      rclcpp::QoS(1).reliable().transient_local());
    // 機上相機的偵測（2026-12-02，M3）：機上的偵測器發 /<ns>/detection（cbba_node 轉給閘道），track 也拿來跟會動的目標。
    // 自己發的火（apriltag_fire）也會收到，label 不同、不影響 track
    onboard_sub_ = create_subscription<swarm_interfaces::msg::Detection>(ns + "/detection", rclcpp::QoS(50).reliable(),
      [this](swarm_interfaces::msg::Detection::SharedPtr d) {
        if (d->position_valid && !d->label.empty()) {
          executor_->addSighting(d->label, d->track_id, Vec3{d->position.x, d->position.y, d->position.z},
          platform_->timeNow());
        }
      });
    presence_sub_ = create_subscription<swarm_interfaces::msg::AgentPresences>(ns + "/agent_presence",
      rclcpp::QoS(5).reliable(), [this](swarm_interfaces::msg::AgentPresences::SharedPtr m) {
        const double t = now().seconds();
        for (const auto & a : m->agents) {
          presence_[a.agent_id] = {Vec3{a.position.x, a.position.y, a.position.z}, t - a.age_s};
        }
      });
    reservations_pub_ = create_publisher<std_msgs::msg::String>(ns + "/patrol_reservations", rclcpp::QoS(1).reliable());
    patrol_goal_sub_ = create_subscription<std_msgs::msg::String>(ns + "/patrol_goal", rclcpp::QoS(10).reliable(),
      [this](std_msgs::msg::String::SharedPtr m) {onPatrolGoal(m->data);});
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
  // Nav2 的 map.yaml＋pgm（P5、8 位元）→ GridRouter。檔案不存在＝這個場景沒有室內的牆（yard），不印警告
  void loadOccupancy(const std::string & yaml_file, double clearance)
  {
    if (yaml_file.empty() || !std::ifstream(yaml_file).good()) {
      return;
    }
    try {
      const YAML::Node m = YAML::LoadFile(yaml_file);
      std::string image = m["image"].as<std::string>();
      if (image.empty() || image[0] != '/') {
        image = yaml_file.substr(0, yaml_file.find_last_of('/') + 1) + image;
      }
      const double res = m["resolution"].as<double>();
      const double ox = m["origin"][0].as<double>();
      const double oy = m["origin"][1].as<double>();
      const double occ_th = m["occupied_thresh"] ? m["occupied_thresh"].as<double>() : 0.65;
      const bool negate = m["negate"] && m["negate"].as<int>() != 0;
      std::ifstream f(image, std::ios::binary);
      std::string magic;
      int w = 0, h = 0, maxv = 0;
      f >> magic;
      const auto skip = [&f]() {   // 空白與 # 開頭的註解
          for (;;) {
            f >> std::ws;
            if (f.peek() != '#') {
              return;
            }
            std::string line;
            std::getline(f, line);
          }
        };
      skip(); f >> w; skip(); f >> h; skip(); f >> maxv;
      f.get();
      if (magic != "P5" || w <= 0 || h <= 0 || maxv != 255) {
        throw std::runtime_error("只支援 8 位元的 P5 pgm（" + magic + "）");
      }
      std::vector<std::uint8_t> px(static_cast<std::size_t>(w) * h);
      f.read(reinterpret_cast<char *>(px.data()), static_cast<std::streamsize>(px.size()));
      std::vector<std::uint8_t> occ(px.size());
      for (std::size_t i = 0; i < px.size(); ++i) {
        const double p = negate ? px[i] / 255.0 : (255.0 - px[i]) / 255.0;   // 佔據機率
        occ[i] = p > occ_th ? 1 : 0;
      }
      ctx_->grid.setMap(w, h, res, ox, oy, occ, clearance);
      for (const auto & b : nofly_) {
        ctx_->grid.blockBox(b.x0, b.y0, b.x1, b.y1);
      }
      RCLCPP_INFO(get_logger(), "室內的牆：%s（%d × %d 格、%.2f m）；路上用格子地圖繞行，離牆 %.2f m%s", yaml_file.c_str(), w, h, res,
        clearance, nofly_.empty() ? "" : "（禁飛區也畫進去）");
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "讀不了 occupancy_map %s：%s（不用室內繞行）", yaml_file.c_str(), e.what());
    }
  }

  // zones.geojson：區域 ID → 頂點（patrol 的 area）。讀不到只警告（用到 area 時才拒絕）
  void loadZones(const std::string & file)
  {
    if (file.empty()) {
      return;
    }
    try {
      const YAML::Node doc = YAML::LoadFile(file);
      for (const auto & f : doc["features"]) {
        const std::string id = f["properties"]["id"].as<std::string>();
        std::vector<Vec3> ring;
        const YAML::Node pts = f["geometry"]["coordinates"][0];
        for (std::size_t i = 0; i + 1 < pts.size(); ++i) {   // 最後一點和第一點相同
          ring.push_back({pts[i][0].as<double>(), pts[i][1].as<double>(), 0.0});
        }
        zones_[id] = ring;
        // 禁飛區：no_entry 含 uav（外框矩形）
        bool nofly = false;
        const YAML::Node no_entry = f["properties"]["no_entry"];
        for (std::size_t k = 0; no_entry && no_entry.IsSequence() && k < no_entry.size(); ++k) {
          nofly = nofly || no_entry[k].as<std::string>() == "uav";
        }
        if (nofly && !ring.empty()) {
          NoFlyBox b{id, ring[0].x, ring[0].x, ring[0].y, ring[0].y};
          for (const Vec3 & q : ring) {
            b.x0 = std::min(b.x0, q.x);
            b.x1 = std::max(b.x1, q.x);
            b.y0 = std::min(b.y0, q.y);
            b.y1 = std::max(b.y1, q.y);
          }
          nofly_.push_back(b);
        }
      }
      RCLCPP_INFO(get_logger(), "patrol 的區域：%zu 個（%s）", zones_.size(), file.c_str());
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "讀不了 zones_file %s：%s（patrol 的 area 不能用）", file.c_str(), e.what());
    }
  }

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
      if (const YAML::Node w = n["waypoints"]; w && w.IsSequence()) {   // patrol
        for (const auto & p : w) {
          if (p.IsSequence() && p.size() >= 2) {
            g.waypoints.push_back({p[0].as<double>(), p[1].as<double>(), 0.0});
          } else if (p.IsMap() && p["x"] && p["y"]) {
            g.waypoints.push_back({p["x"].as<double>(), p["y"].as<double>(), 0.0});
          } else {
            err = "waypoints 的每一點要是 [x, y] 或 {x, y}";
            return false;
          }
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
    if (g.object.rfind("agent:", 0) == 0) {   // track 跟一台鄰機
      g.target_agent = static_cast<std::uint16_t>(std::strtoul(g.object.c_str() + 6, nullptr, 10));
    }
    std::string err;
    std::optional<StepOutcome> rejected;
    bool ok = parseLocation(goal->location_json, g, err) && parseParams(goal->params_json, g, err);
    if (ok && g.action == "patrol" && g.waypoints.empty() && g.params.count("area")) {
      const auto z = zones_.find(g.params["area"]);
      if (z == zones_.end()) {
        ok = false;
        err = "patrol 的 area「" + g.params["area"] + "」找不到（zones_file 沒給或沒有這個區域）";
      } else {
        g.waypoints = z->second;
      }
    }
    if (!ok) {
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
    publishReservations();
  }

  void onPatrolGoal(const std::string & json)
  {
    try {
      const YAML::Node n = YAML::Load(json);
      const std::string point = n["point"] ? n["point"].as<std::string>() : "";
      const double hold = n["hold_s"] ? n["hold_s"].as<double>() : 0.0;
      platform_->setPatrolGoal(point.empty() ? 0 : patrolPointId(point), hold);
    } catch (const YAML::Exception & e) {
      RCLCPP_WARN(get_logger(), "patrol_goal 讀不了：%s", e.what());
    }
  }

  void publishReservations()
  {
    const double t = now().seconds();
    if (t - last_reservations_ < 0.5) {
      return;
    }
    last_reservations_ = t;
    std::string out = "[";
    for (const PatrolReservation & r : platform_->patrolReservations()) {
      char b[96];
      std::snprintf(b, sizeof(b), "%s{\"agent\":%u,\"point_id\":%u,\"remain_s\":%.1f}", out.size() > 1 ? "," : "",
        static_cast<unsigned>(r.agent), static_cast<unsigned>(r.point), r.remain);
      out += b;
    }
    std_msgs::msg::String m;
    m.data = out + "]";
    reservations_pub_->publish(m);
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
    if (const auto tt = executor_->trackedTarget()) {   // track 正在跟的目標（2.17.0，M3）
      f->target_valid = true;
      f->target.x = tt->position.x;
      f->target.y = tt->position.y;
      f->target.z = tt->position.z;
      f->target_track_id = tt->track_id;
      f->target_locked = tt->locked;
    }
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
      // track_id 0（2026-11-27）：tag 101 是「火」這種標記，不是追蹤編號；用它當 track_id 時 event_manager 會把
      // 不同位置的火（都是 101）併成同一個事件（itest demo：兩個相距 33 m 的火併成 ev_1、事件位置來回跳、改版不斷）。
      // 靜止的火靠位置關聯（event_types 的 associate r_m）
      d.track_id = 0;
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
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr reservations_pub_;
  rclcpp::Subscription<swarm_interfaces::msg::AgentPresences>::SharedPtr presence_sub_;
  rclcpp::Subscription<swarm_interfaces::msg::Detection>::SharedPtr onboard_sub_;
  std::map<std::uint16_t, std::pair<Vec3, double>> presence_;   // 鄰機 → (位置, 那則 AGENT_STATE 的時刻)
  std::map<std::string, std::vector<Vec3>> zones_;
  std::vector<NoFlyBox> nofly_;     // 禁飛區（loadZones 讀，建立 UavContext 後交給它）
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr patrol_goal_sub_;
  double last_reservations_{0.0};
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
