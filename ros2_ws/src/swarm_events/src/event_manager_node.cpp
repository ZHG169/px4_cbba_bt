// 事件管理節點（GCS；2026-11-23，docs/l5_l6_plan.md A、B 批）
//
// A 批：L6 範本展開的服務 expand_incident（GCS 是 /gcs/expand_incident）：**只回傳規劃結果，不注入**。
// B 批：L2 累積、L3 關聯、L4 VLM 介面、L5 事件狀態機（swarm_events::IncidentManager）接上 ROS：
//   訂 detections（閘道收到的偵測）→ 事件 → 決定派遣 → 展開（RuleExpander）→ 對每個角色呼叫閘道的 inject_task
//   （incident_id = 事件編號）；改版（incident_updates、目標移動）只注入 TaskSpec、位置或欄位改了的角色（revision + 1）；
//   換範本（中信心的確認任務升級成完整範本）時取消舊範本多出來的角色（cancel_task）。
//   回饋：task_closed（角色完成、取消）、task_reports（失敗碼；E_TARGET_LOST → 誤報）、assignments（角色已指派、執行中）、
//   fallback_request、task_orphaned（P0 沒人接 → 升級、降級派子事件）、incident_updates（UAV 定位、位置）、vlm_result。
//   輸出：incidents（EventIncident，內容變了才發）、vlm_request、operator_notices（給值班，std_msgs/String）、
//   服務 resolve_incident（值班結案、標誤報）。
//
// C 批（2026-11-23）：
//   進度：閘道的 assignments 帶角色進度（swarm_interfaces 2.12.0）；只算 progress_assign_version == assign_version、
//     progress_revision == revision、assign_state RESERVED／ACTIVE 的（換人、改版後的舊進度不算）→ 角色 ASSIGNED／ACTIVE／
//     ARRIVED（arrived 或 phase ARRIVED、ARRIVED_WAITING）／EXECUTING（started）；phase EN_ROUTE、ACCEPTED 一律不算到場
//     （同一次指派改版後重新出發）。事件依角色聚合 DISPATCHED → ON_SITE → EXECUTING → RESOLVED（IncidentManager）
//   核准：訂 approvals：INJECTED → 記角色的 task_id（要核准的角色注入時 task_id 是 0）；REJECTED → 值班判定誤報（FALSE_ALARM）
//   事件結束（任何終態）、R2 到不了：IncidentManager 發 CANCEL → 取消它還開著的角色任務
//   值班規則 R1～R4（照伯宇 event_bridge）：false_alarm_cooldown_s（300）、max_unreachable（2）、escalated_notify_s（30）、
//     upgrade_on_real（false）；resolve_incident 的 verdict REAL = 判真
// 2026-11-25（docs/l5_l6_plan.md 4.6）：必要角色都完成 → AWAITING_REVIEW（事件類型 resolution.mode operator_review）或 RESOLVED（auto）；
//   resolve_incident 的 verdict REDISPATCH = 值班重新派遣（AWAITING_REVIEW 才有效）；判真在 ON_SITE、EXECUTING（2026-11-26）；
//   assign_state PENDING（還沒正式指派）不算 ASSIGNED（升級後只有正式指派才恢復）
// 2026-11-25 階段二（l5_l6_plan.md 4.7）：到場保留（swarm_events::PresenceTracker）：assignments 的釋放紀錄（TASK_RELEASE）＋
//   閘道的 agent_presence（位置、新鮮度）→ 持有者換掉時依原因保留或清掉「已到場」；每 200 ms 重新檢查（寬限期、離開現場）。
//   參數 onsite_radius_m（5）、presence_state_timeout_s（1.5）、manual_takeover_max_s（60）、lost_communication_s（10）、
//   unknown_reason_s（5）。沒有 agent_presence（閘道沒發）時：目前持有者的進度照舊；換掉後只有原因不明的寬限會保留
//   證據：偵測的 attrs（JSON）帶 snapshot_uri、clip_uri、evidence_uri → 注入時帶給閘道（evidence_uri、camera_ids…）
//   告警風暴（2-1 案例 9）：storm_max_per_zone（3；0 = 不合併）、storm_rule（zone_patrol）
//   approval_event_types：這些事件類型的派遣一律要值班核准（場域政策；例如 itest 的 fire；注入時才讀，可以 ros2 param set）
// 2026-12-01（M2，PLN-2）：服務 validate（GCS 是 /gcs/validate）＝ registry/api.md 第 2 節的九層檢查器
//   （swarm_cbba/task_spec_validator）；展開器也打開了前置條件鏈、禁入區、安全距離、天花板的檢查
// 參數：registry_dir、site_dir（必填，和閘道同一份）、rules_file（預設 <site_dir>/event_rules.yaml）；
//   auto_dispatch（true；false = 只判斷、不注入，派遣交給值班）、vlm_enabled（false：沒有 VLM 時直接用 L2 的信心）、
//   on_hours_start／on_hours_end（8／18，time_rule 的上班時段）、retarget_m（3.0）、zone_clearance_m（0.8，站位離禁區邊線）、station_separation_m（2.0，2026-12-07：別的事件的站位要隔多遠，挪不開就依優先級排先後）、
//   state_dir（空 = 不存檔；有的話存 event_manager_state.yaml、事件日誌 incidents.log，重開沿用）、id_prefix（空 = ev＋啟動時刻）。
// 註冊表、場域、規則讀不到或不一致就拒絕啟動。
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "swarm_cbba/registry.hpp"
#include "swarm_cbba/task_spec_validator.hpp"
#include "swarm_events/event_rules.hpp"
#include "swarm_events/expander.hpp"
#include "swarm_events/incident_manager.hpp"
#include "swarm_events/presence.hpp"
#include "swarm_interfaces/msg/agent_presences.hpp"
#include "swarm_interfaces/msg/approval_state.hpp"
#include "swarm_interfaces/msg/detection.hpp"
#include "swarm_interfaces/msg/event_incident.hpp"
#include "swarm_interfaces/msg/fallback_request.hpp"
#include "swarm_interfaces/msg/incident_state.hpp"
#include "swarm_interfaces/msg/task.hpp"
#include "swarm_interfaces/msg/task_assignments.hpp"
#include "swarm_interfaces/msg/task_orphaned.hpp"
#include "swarm_interfaces/msg/task_progress.hpp"
#include "swarm_interfaces/msg/task_report.hpp"
#include "swarm_interfaces/msg/vlm_request.hpp"
#include "swarm_interfaces/msg/vlm_result.hpp"
#include "swarm_interfaces/srv/expand_incident.hpp"
#include "swarm_interfaces/srv/inject_task.hpp"
#include "swarm_interfaces/srv/resolve_incident.hpp"
#include "swarm_interfaces/srv/validate_task_spec.hpp"

namespace
{

using ExpandIncident = swarm_interfaces::srv::ExpandIncident;
using InjectTask = swarm_interfaces::srv::InjectTask;
using ResolveIncident = swarm_interfaces::srv::ResolveIncident;
using ValidateTaskSpec = swarm_interfaces::srv::ValidateTaskSpec;
using swarm_events::Action;
using swarm_events::EventState;
using swarm_events::RoleState;

swarm_interfaces::msg::PlannedRole toMsg(const swarm_events::PlannedRole & r)
{
  swarm_interfaces::msg::PlannedRole m;
  m.role = r.role;
  m.role_index = r.role_index;
  m.role_count = r.role_count;
  m.platform = r.platform;
  m.platform_code = r.platform_code;
  m.required_capabilities = r.required_capabilities;
  m.priority = r.priority;
  m.position.x = r.x;
  m.position.y = r.y;
  m.position.z = r.z;
  m.location_source = r.location_source;
  m.optional = r.optional;
  m.skip_satisfies = r.skip_satisfies;
  m.all_or_nothing = r.all_or_nothing;
  m.precedence = r.precedence;
  m.distinct_agent_set = r.distinct_agent_set;
  m.sync_window_s = r.sync_window_s;
  m.fallback_template = r.fallback_template;
  m.requires_approval = r.requires_approval;
  m.expires_s = static_cast<float>(r.expires_s);
  m.value = static_cast<float>(r.value);
  m.service_time_s = static_cast<float>(r.service_time_s);
  m.retarget = r.retarget;
  m.spec = r.spec;
  return m;
}

class EventManagerNode : public rclcpp::Node
{
public:
  EventManagerNode()
  : Node("event_manager")
  {
    const std::string registry_dir = declare_parameter<std::string>("registry_dir", "");
    const std::string site_dir = declare_parameter<std::string>("site_dir", "");
    std::string rules_file = declare_parameter<std::string>("rules_file", "");
    auto_dispatch_ = declare_parameter<bool>("auto_dispatch", true);
    state_dir_ = declare_parameter<std::string>("state_dir", "");
    swarm_events::ManagerConfig cfg;
    cfg.vlm_enabled = declare_parameter<bool>("vlm_enabled", false);
    cfg.on_hours_start = static_cast<int>(declare_parameter<int64_t>("on_hours_start", 8));
    cfg.on_hours_end = static_cast<int>(declare_parameter<int64_t>("on_hours_end", 18));
    cfg.retarget_m = declare_parameter<double>("retarget_m", 3.0);
    // 站位、安全錨點離禁入區邊線的距離（2026-11-30，原本寫死 0.5 m）：機身半徑＋裕度，要和 Nav2 禁區層的膨脹一致
    zone_clearance_m_ = declare_parameter<double>("zone_clearance_m", swarm_events::kZoneClearance);
    // 站位間距（2026-12-07）：同平台的站位要隔這麼遠（別的事件還開著的角色）；0 = 不檢查
    station_separation_m_ = declare_parameter<double>("station_separation_m", swarm_events::kStationSeparation);
    retarget_m_ = cfg.retarget_m;
    cfg.id_prefix = declare_parameter<std::string>("id_prefix", "");
    cfg.storm_max_per_zone = static_cast<int>(declare_parameter<int64_t>("storm_max_per_zone", 3));
    cfg.storm_rule = declare_parameter<std::string>("storm_rule", "zone_patrol");
    cfg.false_alarm_cooldown_s = declare_parameter<double>("false_alarm_cooldown_s", 300.0);
    cfg.max_unreachable = static_cast<int>(declare_parameter<int64_t>("max_unreachable", 2));
    cfg.escalated_notify_s = declare_parameter<double>("escalated_notify_s", 30.0);
    cfg.upgrade_on_real = declare_parameter<bool>("upgrade_on_real", false);
    // 到場保留（2026-11-25，事件狀態確認；swarm_events/presence.hpp）
    swarm_events::PresenceConfig pc;
    pc.onsite_radius_m = declare_parameter<double>("onsite_radius_m", pc.onsite_radius_m);
    pc.state_timeout_s = declare_parameter<double>("presence_state_timeout_s", pc.state_timeout_s);
    pc.manual_takeover_max_s = declare_parameter<double>("manual_takeover_max_s", pc.manual_takeover_max_s);
    pc.lost_communication_s = declare_parameter<double>("lost_communication_s", pc.lost_communication_s);
    pc.unknown_reason_s = declare_parameter<double>("unknown_reason_s", pc.unknown_reason_s);
    presence_ = swarm_events::PresenceTracker(pc);
    // 注入時才讀（可以用 ros2 param set 改；要清空時給一個不存在的名稱，例如 ['none']）
    declare_parameter<std::vector<std::string>>("approval_event_types", std::vector<std::string>{});
    if (registry_dir.empty() || site_dir.empty()) {
      throw std::invalid_argument("event_manager 要 registry_dir、site_dir");
    }
    if (rules_file.empty()) {
      rules_file = site_dir + "/event_rules.yaml";
    }
    registry_ = swarm_cbba::loadRegistry(registry_dir);
    site_ = swarm_cbba::loadSite(site_dir);
    rules_ = swarm_events::loadEventRules(rules_file);
    std::string bad;
    for (const auto & e : swarm_cbba::checkRegistry(registry_)) {
      bad += "\n  " + e;
    }
    for (const auto & e : swarm_events::checkEventRules(rules_, registry_, &site_)) {
      bad += "\n  " + e;
    }
    if (!bad.empty()) {
      throw std::runtime_error("註冊表或事件範本有錯，拒絕啟動：" + bad);
    }
    if (cfg.storm_max_per_zone > 0 && rules_.rule(cfg.storm_rule) == nullptr) {
      RCLCPP_WARN(get_logger(), "沒有告警風暴的範本 %s：不合併（storm_max_per_zone 當成 0）", cfg.storm_rule.c_str());
      cfg.storm_max_per_zone = 0;
    }
    if (cfg.id_prefix.empty()) {
      // 沒有存檔時事件編號要和重開前不同（閘道的冪等鍵用 incident_id）；有存檔時編號計數會讀回來
      cfg.id_prefix = state_dir_.empty() ?
        "ev" + std::to_string(static_cast<long>(std::fmod(nowSec(), 1e6))) : std::string("ev");
    }
    manager_ = std::make_unique<swarm_events::IncidentManager>(registry_, site_, rules_, cfg);
    loadState();

    // ---------- A 批：只回傳規劃結果的展開服務 ----------
    expand_srv_ = create_service<ExpandIncident>("expand_incident",
        [this](const std::shared_ptr<ExpandIncident::Request> req, std::shared_ptr<ExpandIncident::Response> res) {
          onExpand(*req, *res);
        });
    // PLN-2 九層檢查器（M2，2026-12-01；registry/api.md 第 2 節的 /validate）：規劃器、積木編輯器注入前先問
    validate_srv_ = create_service<ValidateTaskSpec>("validate",
        [this](const std::shared_ptr<ValidateTaskSpec::Request> req, std::shared_ptr<ValidateTaskSpec::Response> res) {
          res->response = swarm_cbba::handleValidateRequest(req->request, registry_, &site_);
          res->ok = res->response.rfind("{\"schema_version\":\"1.0\",\"ok\":true", 0) == 0;
          RCLCPP_INFO(get_logger(), "validate：%s", res->ok ? "通過" : "有錯誤");
        });

    // ---------- B 批：事件狀態機 ----------
    const auto latched = rclcpp::QoS(100).reliable().transient_local();
    incidents_pub_ = create_publisher<swarm_interfaces::msg::EventIncident>("incidents", latched);
    vlm_pub_ = create_publisher<swarm_interfaces::msg::VlmRequest>("vlm_request", rclcpp::QoS(20).reliable());
    notice_pub_ = create_publisher<std_msgs::msg::String>("operator_notices", rclcpp::QoS(50).reliable());
    cancel_pub_ = create_publisher<swarm_interfaces::msg::Task>("cancel_task", rclcpp::QoS(20).reliable());
    inject_client_ = create_client<InjectTask>("inject_task");
    resolve_srv_ = create_service<ResolveIncident>("resolve_incident",
        [this](const std::shared_ptr<ResolveIncident::Request> req, std::shared_ptr<ResolveIncident::Response> res) {
          onResolve(*req, *res);
        });
    const auto reliable = rclcpp::QoS(100).reliable();
    det_sub_ = create_subscription<swarm_interfaces::msg::Detection>("detections", reliable,
        [this](const swarm_interfaces::msg::Detection & m) {onDetection(m);});
    // 訂閱一律 volatile：發布端不論 volatile 或 transient_local 都配得上（訂閱要 transient_local 時，volatile 的發布端會收不到）
    update_sub_ = create_subscription<swarm_interfaces::msg::IncidentState>("incident_updates", reliable,
        [this](const swarm_interfaces::msg::IncidentState & m) {
          handle(manager_->onIncidentUpdate(m.incident_id, m.incident_revision, m.position_valid, m.position.x,
          m.position.y, nowSec()));
        });
    closed_sub_ = create_subscription<swarm_interfaces::msg::Task>("task_closed", reliable,
        [this](const swarm_interfaces::msg::Task & m) {onTaskClosed(m);});
    report_sub_ = create_subscription<swarm_interfaces::msg::TaskReport>("task_reports", reliable,
        [this](const swarm_interfaces::msg::TaskReport & m) {onTaskReport(m);});
    assign_sub_ = create_subscription<swarm_interfaces::msg::TaskAssignments>("assignments", reliable,
        [this](const swarm_interfaces::msg::TaskAssignments & m) {onAssignments(m);});
    fallback_sub_ = create_subscription<swarm_interfaces::msg::FallbackRequest>("fallback_request", reliable,
        [this](const swarm_interfaces::msg::FallbackRequest & m) {onFallback(m);});
    orphan_sub_ = create_subscription<swarm_interfaces::msg::TaskOrphaned>("task_orphaned", reliable,
        [this](const swarm_interfaces::msg::TaskOrphaned & m) {onOrphaned(m);});
    approval_sub_ = create_subscription<swarm_interfaces::msg::ApprovalState>("approvals", reliable,
        [this](const swarm_interfaces::msg::ApprovalState & m) {onApproval(m);});
    vlm_sub_ = create_subscription<swarm_interfaces::msg::VlmResult>("vlm_result", reliable,
        [this](const swarm_interfaces::msg::VlmResult & m) {
          RCLCPP_INFO(get_logger(), "VLM %s：%s %.2f %s", m.event_id.c_str(), m.verdict.c_str(), m.confidence,
          m.evidence.c_str());
          handle(manager_->onVlmResult(m.event_id, m.verdict, m.confidence, nowSec()));
        });
    presence_sub_ = create_subscription<swarm_interfaces::msg::AgentPresences>("agent_presence", reliable,
        [this](const swarm_interfaces::msg::AgentPresences & m) {
          const double now = nowSec();
          for (const auto & a : m.agents) {
            seen_[a.agent_id] = SeenAgent{a.position.x, a.position.y, a.age_s, now};
          }
        });
    timer_ = create_wall_timer(std::chrono::milliseconds(200), [this]() {
          std::vector<Action> acts = manager_->step(nowSec());
          const auto more = recheckPresence(nowSec());   // 寬限期到期、載具離開現場
          acts.insert(acts.end(), more.begin(), more.end());
          handle(acts);
        });
    RCLCPP_INFO(get_logger(), "事件範本 %s：%zu 條規則；自動派遣 %s、VLM %s、上班時段 %d～%d 時、告警風暴上限 %d%s",
      rules_file.c_str(), rules_.rules.size(), auto_dispatch_ ? "開" : "關", cfg.vlm_enabled ? "開" : "關",
      cfg.on_hours_start, cfg.on_hours_end, cfg.storm_max_per_zone,
      state_dir_.empty() ? "" : ("；存檔 " + state_dir_).c_str());
  }

private:
  // 每個角色注入的紀錄
  struct RoleInj
  {
    std::uint64_t task_id{0};
    std::uint16_t revision{0};
    bool has_fallback{false};
  };
  struct Injected
  {
    std::string rule;
    swarm_events::Plan plan;
    std::map<std::string, RoleInj> roles;
  };

  double nowSec() {return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();}

  // ================= A 批 =================
  void onExpand(const ExpandIncident::Request & req, ExpandIncident::Response & res)
  {
    swarm_events::Incident inc;
    inc.event_id = req.event_id;
    inc.event_type = req.event_type;
    inc.revision = req.incident_revision;
    inc.x = req.location.x;
    inc.y = req.location.y;
    inc.z = req.location.z;
    inc.radius_m = req.radius_m;
    inc.zone = req.zone;
    inc.track_id = req.track_id;
    inc.asset = req.asset;
    swarm_events::ExpandOptions opt;
    opt.zone_clearance_m = zone_clearance_m_;
    opt.rule = req.rule;
    for (const auto id : req.available_agents) {
      opt.available.push_back(static_cast<cbba_core::AgentId>(id));
    }
    const swarm_events::Plan plan = swarm_events::expand(inc, rules_, registry_, site_, opt);
    res.ok = plan.ok;
    res.code = plan.code;
    res.reason = plan.reason;
    res.rule = plan.rule;
    res.zone = plan.zone;
    res.warnings = plan.warnings;
    res.plan_json = plan.json;
    for (const auto & r : plan.roles) {
      res.roles.push_back(toMsg(r));
    }
    if (plan.ok) {
      RCLCPP_INFO(get_logger(), "展開 %s（%s rev %u）→ 規則 %s、%zu 個角色、%zu 個警告（只回傳，不注入）",
        req.event_id.c_str(), req.event_type.c_str(), req.incident_revision, plan.rule.c_str(), plan.roles.size(),
        plan.warnings.size());
    } else {
      RCLCPP_WARN(get_logger(), "展開 %s（%s）失敗：%s %s", req.event_id.c_str(), req.event_type.c_str(),
        plan.code.c_str(), plan.reason.c_str());
    }
  }

  // ================= B 批：輸入 =================
  void onDetection(const swarm_interfaces::msg::Detection & m)
  {
    swarm_events::DetectionIn d;
    d.agent_id = m.agent_id;
    d.seq = m.detection_seq;
    d.detector = m.detector;
    d.label = m.label;
    d.source = m.source;
    d.score = m.score;
    d.track_id = m.track_id;
    d.position_valid = m.position_valid;
    d.x = m.position.x;
    d.y = m.position.y;
    d.z = m.position.z;
    if (!m.attrs.empty()) {
      // attrs 是 JSON（YAML 的子集）：只取證據的參照，其他不管；壞掉的忽略
      try {
        const YAML::Node a = YAML::Load(m.attrs);
        if (a.IsMap()) {
          d.snapshot_uri = a["snapshot_uri"] ? a["snapshot_uri"].as<std::string>() : std::string();
          d.clip_uri = a["clip_uri"] ? a["clip_uri"].as<std::string>() : std::string();
          d.evidence_uri = a["evidence_uri"] ? a["evidence_uri"].as<std::string>() : std::string();
        }
      } catch (const std::exception &) {
      }
    }
    handle(manager_->onDetection(d, nowSec()));
  }

  void onTaskClosed(const swarm_interfaces::msg::Task & m)
  {
    const auto it = task_role_.find(m.task_id);
    if (it == task_role_.end() || m.status == swarm_interfaces::msg::Task::OPEN) {
      return;
    }
    const RoleState st = m.status == swarm_interfaces::msg::Task::DONE ? RoleState::DONE : RoleState::CANCELLED;
    closed_tasks_.insert(m.task_id);
    handle(manager_->onRoleState(it->second.first, it->second.second, st, "", nowSec()));
    releaseHeld(m.task_id);
  }

  // 站位被擋住、先不注入的角色（2026-12-07）：擋住它的任務結束 → 這個事件重新展開（站位重算），注入暫緩的角色
  void releaseHeld(std::uint64_t closed)
  {
    const auto who = task_role_.find(closed);
    if (who == task_role_.end()) {
      return;
    }
    const std::string label = who->second.first + " " + who->second.second;   // 擋住的是「事件 角色」
    std::set<std::string> events;
    for (const auto & [event_id, roles] : held_) {
      for (const auto & [role, blocker] : roles) {
        if (blocker == label) {
          RCLCPP_INFO(get_logger(), "%s 角色 %s：擋住它的 %s（任務 %llu）結束了，重新展開、注入", event_id.c_str(),
            role.c_str(), label.c_str(), static_cast<unsigned long long>(closed));
          events.insert(event_id);
        }
      }
    }
    for (const auto & event_id : events) {
      const auto * rec = manager_->find(event_id);
      const auto inj = injected_.find(event_id);
      if (rec == nullptr || inj == injected_.end() || swarm_events::isTerminal(rec->state)) {
        held_.erase(event_id);
        continue;
      }
      Action a;
      a.kind = Action::Kind::REPLAN;
      a.event_id = event_id;
      a.rule = inj->second.rule;
      a.incident_revision = rec->incident_revision;
      a.plan_version = rec->plan_version;
      expandAndInject(a);
    }
  }

  // 別的事件還開著的角色的站位（展開時要隔開）
  std::vector<swarm_events::Station> occupiedStations(const std::string & except) const
  {
    std::vector<swarm_events::Station> out;
    for (const auto & [event_id, inj] : injected_) {
      if (event_id == except) {
        continue;
      }
      const auto held = held_.find(event_id);
      for (const auto & r : inj.plan.roles) {
        // 已經送出注入的都算（回覆還沒回來、task_id 還是 0 的也算：同時來的幾個事件一個接一個展開）；
        // 暫緩的（還沒注入）、結束的不算
        const auto ri = inj.roles.find(r.role);
        if (ri == inj.roles.end() || closed_tasks_.count(ri->second.task_id) ||
          (held != held_.end() && held->second.count(r.role)))
        {
          continue;
        }
        out.push_back(swarm_events::Station{r.platform, r.station_x, r.station_y, event_id + " " + r.role,
          ri->second.task_id, r.priority});
      }
    }
    return out;
  }

  void onTaskReport(const swarm_interfaces::msg::TaskReport & m)
  {
    const auto it = task_role_.find(m.task_id);
    if (it == task_role_.end() || m.success) {
      return;   // 成功看 task_closed（DONE）
    }
    handle(manager_->onRoleState(it->second.first, it->second.second, RoleState::FAILED, m.failure_code, nowSec()));
  }

  void onAssignments(const swarm_interfaces::msg::TaskAssignments & m)
  {
    std::vector<Action> acts;
    for (const auto & t : m.tasks) {
      const auto it = task_role_.find(t.task_id);
      if (it == task_role_.end()) {
        continue;
      }
      // 已經結束的角色（task_closed 先到）不再被晚到的 assignments 改回去
      if (const auto * rec = manager_->find(it->second.first)) {
        const auto rs = rec->roles.find(it->second.second);
        if (rs != rec->roles.end() && (rs->second.state == RoleState::DONE ||
          rs->second.state == RoleState::CANCELLED || rs->second.state == RoleState::SKIPPED))
        {
          continue;
        }
      }
      last_assignment_[t.task_id] = t;
      const auto more = applyRole(t.task_id, nowSec());
      acts.insert(acts.end(), more.begin(), more.end());
    }
    handle(acts);
  }

  // 一個角色任務：有效進度（roleOf）＋釋放原因與載具位置（PresenceTracker）→ 角色狀態，變了才交給 IncidentManager
  std::vector<Action> applyRole(std::uint64_t task_id, double now)
  {
    const auto ta = last_assignment_.find(task_id);
    const auto it = task_role_.find(task_id);
    if (ta == last_assignment_.end() || it == task_role_.end()) {
      return {};
    }
    const auto & t = ta->second;
    swarm_events::RoleObservation obs;
    obs.base = roleOf(t);
    obs.assignee = t.assignee_id;
    obs.assign_version = t.assign_version;
    obs.has_release = t.released_assign_version != 0;
    obs.released_executor = t.released_executor;
    obs.released_version = t.released_assign_version;
    obs.release_reason = static_cast<cbba_core::ReleaseReason>(t.release_reason);
    const auto inj = injected_.find(it->second.first);
    if (inj != injected_.end()) {
      for (const auto & r : inj->second.plan.roles) {
        if (r.role == it->second.second) {
          obs.site_x = r.x;
          obs.site_y = r.y;
        }
      }
    }
    const auto res = presence_.update(task_id, obs, [this, now](std::uint16_t agent) {
          return seenAgent(agent, now);
        }, now);
    if (!res.note.empty()) {
      RCLCPP_INFO(get_logger(), "%s 角色 %s：%s", it->second.first.c_str(), it->second.second.c_str(), res.note.c_str());
    }
    std::vector<Action> out;
    if (!res.alert.empty()) {
      Action a;
      a.kind = Action::Kind::NOTIFY;
      a.event_id = it->second.first;
      a.text = it->second.first + " 角色 " + it->second.second + "：" + res.alert;
      out.push_back(a);
    }
    auto & last = assign_state_[task_id];   // 一開始 PLANNED：還沒指派的不用報
    if (last == res.state) {
      return out;
    }
    last = res.state;
    const auto more = manager_->onRoleState(it->second.first, it->second.second, res.state, "", now);
    out.insert(out.end(), more.begin(), more.end());
    return out;
  }

  std::vector<Action> recheckPresence(double now)
  {
    std::vector<Action> out;
    for (auto it = last_assignment_.begin(); it != last_assignment_.end(); ) {
      // 結束的角色（task_closed、取消）、結束的事件不再看
      bool open = false;
      const auto tr = task_role_.find(it->first);
      if (tr != task_role_.end()) {
        const auto * rec = manager_->find(tr->second.first);
        if (rec != nullptr && !swarm_events::isTerminal(rec->state)) {
          const auto rs = rec->roles.find(tr->second.second);
          open = rs == rec->roles.end() || (rs->second.state != RoleState::DONE &&
            rs->second.state != RoleState::CANCELLED && rs->second.state != RoleState::SKIPPED);
        }
      }
      if (!open) {
        presence_.forget(it->first);
        it = last_assignment_.erase(it);
        continue;
      }
      const auto more = applyRole(it->first, now);
      out.insert(out.end(), more.begin(), more.end());
      ++it;
    }
    return out;
  }

  std::optional<swarm_events::AgentSeen> seenAgent(std::uint16_t agent, double now) const
  {
    const auto it = seen_.find(agent);
    if (it == seen_.end()) {
      return std::nullopt;
    }
    return swarm_events::AgentSeen{it->second.x, it->second.y, it->second.age_s + (now - it->second.received)};
  }

  // 一筆分配（含進度）→ 角色狀態；進度只算目前正式指派版本、目前 revision 的
  static RoleState roleOf(const swarm_interfaces::msg::TaskAssignment & t)
  {
    using TA = swarm_interfaces::msg::TaskAssignment;
    using TP = swarm_interfaces::msg::TaskProgress;
    if (t.assign_state == TA::NONE) {
      return RoleState::PLANNED;
    }
    const bool accepted = t.assign_state == TA::RESERVED || t.assign_state == TA::ACTIVE;
    if (!accepted) {
      return RoleState::PLANNED;   // PENDING：還沒正式指派（2026-11-25：只有出價、待接受都不算接手）
    }
    const RoleState base = t.assign_state == TA::ACTIVE ? RoleState::ACTIVE : RoleState::ASSIGNED;
    const bool valid = accepted && t.progress_assign_version != 0 && t.progress_assign_version == t.assign_version &&
      t.progress_revision == t.revision;
    if (!valid || t.phase == TP::PHASE_EN_ROUTE || t.phase == TP::PHASE_ACCEPTED) {
      return base;
    }
    const auto has = [&t](const char * name) {
        return std::find(t.milestones.begin(), t.milestones.end(), name) != t.milestones.end();
      };
    if (has("started")) {
      return RoleState::EXECUTING;
    }
    if (has("arrived") || t.phase == TP::PHASE_ARRIVED || t.phase == TP::PHASE_ARRIVED_WAITING) {
      return RoleState::ARRIVED;
    }
    return base;
  }

  void onApproval(const swarm_interfaces::msg::ApprovalState & m)
  {
    using AS = swarm_interfaces::msg::ApprovalState;
    const auto inj = injected_.find(m.incident_id);
    if (inj == injected_.end()) {
      return;   // 不是這裡派的
    }
    if (m.state == AS::INJECTED && m.task_id != 0) {
      RoleInj & ri = inj->second.roles[m.role];
      if (ri.task_id != m.task_id) {
        ri.task_id = m.task_id;
        task_role_[m.task_id] = {m.incident_id, m.role};
        RCLCPP_INFO(get_logger(), "%s 角色 %s 核准後注入 → 任務 %llu", m.incident_id.c_str(), m.role.c_str(),
          static_cast<unsigned long long>(m.task_id));
        publishChanged();
        saveState();
      }
    } else if (m.state == AS::REJECTED) {
      handle(manager_->resolve(m.incident_id, true, "拒絕核准（" + m.operator_name +
        (m.note.empty() ? "" : "：" + m.note) + "）", nowSec()));
    }
  }

  void onFallback(const swarm_interfaces::msg::FallbackRequest & m)
  {
    // 閘道對同一次失效（failure_version）可能重送：只處理一次
    const std::string key = m.incident_id + "#" + std::to_string(m.failure_version) + "#" + std::to_string(m.task_id);
    if (!fallback_seen_.insert(key).second) {
      return;
    }
    handle(manager_->onEscalate(m.incident_id, "閘道 FallbackRequest：" + m.reason_text, m.fallback_template,
      nowSec()));
  }

  void onOrphaned(const swarm_interfaces::msg::TaskOrphaned & m)
  {
    // P0 沒人接、整組失效：有 fallback_template 的角色由閘道發 FallbackRequest（onFallback），這裡只處理沒有的
    if (m.reason != swarm_interfaces::msg::TaskOrphaned::P0_UNASSIGNED &&
      m.reason != swarm_interfaces::msg::TaskOrphaned::GROUP_BROKEN)
    {
      return;
    }
    const auto it = task_role_.find(m.task.task_id);
    if (it == task_role_.end()) {
      return;
    }
    const auto inj = injected_.find(it->second.first);
    if (inj == injected_.end() || inj->second.roles[it->second.second].has_fallback) {
      return;
    }
    if (!orphan_seen_.insert(it->second.first + "#" + std::to_string(m.reason)).second) {
      return;
    }
    handle(manager_->onEscalate(it->second.first, "task_orphaned：" + m.detail, "", nowSec()));
  }

  void onResolve(const ResolveIncident::Request & req, ResolveIncident::Response & res)
  {
    if (req.operator_name.empty()) {
      res.ok = false;
      res.reason = "要填 operator_name";
      return;
    }
    const auto * rec = manager_->find(req.event_id);
    if (rec == nullptr) {
      res.ok = false;
      res.reason = "沒有事件 " + req.event_id;
      return;
    }
    if (swarm_events::isTerminal(rec->state)) {
      res.ok = false;
      res.reason = std::string("事件已經結案（") + swarm_events::stateName(rec->state) + "）";
      res.state = swarm_events::stateName(rec->state);
      return;
    }
    const std::string who = req.operator_name + (req.note.empty() ? "" : "：" + req.note);
    if (req.verdict == ResolveIncident::Request::VERDICT_REAL && !req.false_alarm) {
      const auto acts = manager_->confirmReal(req.event_id, who, nowSec());
      if (acts.empty()) {
        res.ok = false;
        res.reason = std::string("判真只能用在已到場（ON_SITE、EXECUTING）的事件（現在 ") + swarm_events::stateName(rec->state) + "）";
        res.state = swarm_events::stateName(rec->state);
        return;
      }
      handle(acts);
    } else if (req.verdict == ResolveIncident::Request::VERDICT_REDISPATCH && !req.false_alarm) {
      const auto acts = manager_->redispatch(req.event_id, who, nowSec());
      if (acts.empty()) {
        res.ok = false;
        res.reason = std::string("重新派遣只能用在等值班判斷（AWAITING_REVIEW）的事件（現在 ") +
          swarm_events::stateName(rec->state) + "）";
        res.state = swarm_events::stateName(rec->state);
        return;
      }
      handle(acts);
    } else {
      const bool false_alarm = req.false_alarm || req.verdict == ResolveIncident::Request::VERDICT_FALSE_ALARM;
      handle(manager_->resolve(req.event_id, false_alarm, who, nowSec()));
    }
    res.ok = true;
    res.state = swarm_events::stateName(manager_->find(req.event_id)->state);
  }

  // ================= B 批：執行動作 =================
  void handle(const std::vector<Action> & acts)
  {
    for (const auto & a : acts) {
      switch (a.kind) {
        case Action::Kind::NOTIFY: {
            RCLCPP_WARN(get_logger(), "值班：%s", a.text.c_str());
            std_msgs::msg::String s;
            s.data = a.text;
            notice_pub_->publish(s);
            break;
          }
        case Action::Kind::VLM_REQUEST:
          requestVlm(a);
          break;
        case Action::Kind::CANCEL:
          cancelRoles(a.event_id);
          break;
        case Action::Kind::DISPATCH:
        case Action::Kind::REPLAN:
          if (!auto_dispatch_) {
            const auto more = manager_->onDispatchResult(a.event_id, false, {}, "自動派遣關閉（auto_dispatch false）",
                nowSec());
            flushLog();
            handle(more);
          } else {
            expandAndInject(a);
          }
          break;
      }
    }
    flushLog();
    publishChanged();
    saveState();
  }

  // 事件結束、R2 到不了：還開著的角色任務取消（做完、已取消、略過的不送；同一個任務只送一次）
  void cancelRoles(const std::string & id)
  {
    const auto * r = manager_->find(id);
    const auto inj = injected_.find(id);
    if (r == nullptr || inj == injected_.end()) {
      return;
    }
    for (const auto & [role, ri] : inj->second.roles) {
      const auto st = r->roles.find(role);
      const bool open = st == r->roles.end() || (st->second.state != RoleState::DONE &&
        st->second.state != RoleState::CANCELLED && st->second.state != RoleState::SKIPPED);
      if (ri.task_id == 0 || !open || !cancelled_.insert(ri.task_id).second) {
        continue;
      }
      swarm_interfaces::msg::Task t;
      t.task_id = ri.task_id;
      cancel_pub_->publish(t);
      RCLCPP_INFO(get_logger(), "%s %s：取消角色 %s（任務 %llu）", id.c_str(), swarm_events::stateName(r->state),
        role.c_str(), static_cast<unsigned long long>(ri.task_id));
    }
  }

  void requestVlm(const Action & a)
  {
    const auto * rec = manager_->find(a.event_id);
    const auto * et = rec ? registry_.eventType(rec->event_type) : nullptr;
    if (rec == nullptr || et == nullptr) {
      return;
    }
    swarm_interfaces::msg::VlmRequest m;
    m.event_id = rec->event_id;
    m.event_type = rec->event_type;
    m.prompt_id = et->vlm_prompt_id;
    m.samples = static_cast<std::uint8_t>(et->vlm_samples);
    m.timeout_s = static_cast<float>(et->vlm_timeout_s);
    m.position.x = rec->x;
    m.position.y = rec->y;
    m.position.z = rec->z;
    m.sources.assign(rec->sources.begin(), rec->sources.end());
    vlm_pub_->publish(m);
    RCLCPP_INFO(get_logger(), "%s 送 VLM 驗證（%s）", rec->event_id.c_str(), m.prompt_id.c_str());
  }

  void expandAndInject(const Action & a)
  {
    const auto * rec = manager_->find(a.event_id);
    if (rec == nullptr) {
      return;
    }
    swarm_events::Incident inc;
    inc.event_id = rec->event_id;
    inc.event_type = rec->event_type;
    inc.revision = rec->incident_revision;
    inc.x = rec->x;
    inc.y = rec->y;
    inc.z = rec->z;
    inc.radius_m = rec->radius_m;
    inc.zone = rec->zone;
    inc.track_id = rec->track_id ? "trk_" + std::to_string(rec->track_id) : std::string();
    // locate: asset（熱異常、儀表異常，2026-12-10）：偵測位置最近的設備（10 m 內）；找不到時範本的 {asset: …} 展開會失敗、交給值班
    if (const auto * et = registry_.eventType(rec->event_type); et != nullptr && et->locate == "asset") {
      inc.asset = swarm_events::nearestAsset(site_, rec->x, rec->y);
    }
    swarm_events::ExpandOptions opt;
    opt.zone_clearance_m = zone_clearance_m_;
    opt.rule = a.rule;
    opt.occupied = occupiedStations(a.event_id);
    opt.station_separation_m = station_separation_m_;
    const swarm_events::Plan plan = swarm_events::expand(inc, rules_, registry_, site_, opt);
    const double now = nowSec();
    if (!plan.ok) {
      RCLCPP_WARN(get_logger(), "%s 展開 %s 失敗：%s %s", a.event_id.c_str(), a.rule.c_str(), plan.code.c_str(),
        plan.reason.c_str());
      const auto more = manager_->onDispatchResult(a.event_id, false, {}, plan.code + " " + plan.reason, now);
      flushLog();
      handle(more);
      return;
    }
    for (const auto & w : plan.warnings) {
      RCLCPP_INFO(get_logger(), "%s 展開警告：%s", a.event_id.c_str(), w.c_str());
    }
    for (const auto & r : plan.roles) {   // 站位挪開（2026-12-07）：itest S1 讀這一行
      if (r.location_source.find("-> spaced") != std::string::npos) {
        RCLCPP_INFO(get_logger(), "%s 角色 %s 站位挪開：%s（離別的站位〔別的事件或同一組〕至少 %.1f m）", a.event_id.c_str(), r.role.c_str(),
          r.location_source.c_str(), station_separation_m_);
      }
    }
    if (!inject_client_->service_is_ready()) {
      const auto more = manager_->onDispatchResult(a.event_id, false, {}, "閘道的 inject_task 沒有回應", now);
      flushLog();
      handle(more);
      return;
    }
    Injected & inj = injected_[a.event_id];
    std::vector<std::string> to_inject;
    if (a.kind == Action::Kind::DISPATCH || inj.rule != a.rule) {
      // 新的派遣、或換範本：舊範本多出來的角色取消
      for (const auto & [role, ri] : inj.roles) {
        const bool kept = std::any_of(plan.roles.begin(), plan.roles.end(),
            [&role](const swarm_events::PlannedRole & r) {return r.role == role;});
        if (!kept && ri.task_id != 0) {
          swarm_interfaces::msg::Task t;
          t.task_id = ri.task_id;
          cancel_pub_->publish(t);
          RCLCPP_INFO(get_logger(), "%s 換範本 %s → %s：取消角色 %s", a.event_id.c_str(), inj.rule.c_str(),
            a.rule.c_str(), role.c_str());
        }
      }
      for (const auto & r : plan.roles) {
        to_inject.push_back(r.role);
      }
    } else {
      to_inject = swarm_events::changedRoles(inj.plan, plan, retarget_m_);
    }
    // 先前因為站位被擋住而暫緩的角色，這次也要注入（擋住的任務結束後由 releaseHeld 進來）
    auto & held = held_[a.event_id];
    for (const auto & [role, task] : held) {
      if (std::find(to_inject.begin(), to_inject.end(), role) == to_inject.end()) {
        to_inject.push_back(role);
      }
    }
    held.clear();
    inj.rule = a.rule;
    inj.plan = plan;
    std::vector<std::pair<std::string, bool>> roles;
    for (const auto & r : plan.roles) {
      roles.emplace_back(r.role, r.optional);
    }
    handle(manager_->onDispatchResult(a.event_id, true, roles, "", now));
    RCLCPP_INFO(get_logger(), "%s %s %s（plan %u）：注入 %zu／%zu 個角色", a.event_id.c_str(),
      swarm_events::actionName(a.kind), a.rule.c_str(), a.plan_version, to_inject.size(), plan.roles.size());
    const auto approval_types = get_parameter("approval_event_types").as_string_array();
    for (const auto & r : plan.roles) {
      if (std::find(to_inject.begin(), to_inject.end(), r.role) == to_inject.end()) {
        continue;
      }
      RoleInj & ri = inj.roles[r.role];
      // 站位離別的進行中任務太近、Planner 挪不開（2026-12-07；2-1 驗收情境 5「兩事件同時：依優先級，P0 先處理」）：
      // 優先級比擋住它的高 → 照常注入（CBBA 的搶占處理）；同級或比較低 → 還沒注入過的先不注入，等擋住它的結束再注入
      // （已經注入過的照常改版：已經有人在做）
      if (!r.blocked_by.empty()) {
        if (static_cast<int>(r.priority) < r.blocked_priority) {
          RCLCPP_INFO(get_logger(), "%s 角色 %s：站位離 %s 不到 %.1f m、挪不開；P%u 比 P%d 高，照常注入（交給搶占）",
            a.event_id.c_str(), r.role.c_str(), r.blocked_by.c_str(), station_separation_m_, r.priority, r.blocked_priority);
        } else if (ri.task_id == 0) {
          held[r.role] = r.blocked_by;
          RCLCPP_WARN(get_logger(), "%s 角色 %s：站位離 %s 不到 %.1f m、挪不開 → 排在它後面（P%u 不比 P%d 高），先不注入",
            a.event_id.c_str(), r.role.c_str(), r.blocked_by.c_str(), station_separation_m_, r.priority, r.blocked_priority);
          continue;
        }
      }
      const std::uint16_t revision = static_cast<std::uint16_t>(ri.revision + 1);
      auto req = std::make_shared<InjectTask::Request>();
      req->incident_id = a.event_id;
      req->role = r.role;
      req->revision = revision;
      req->incident_revision = rec->incident_revision;
      req->platform = r.platform_code;
      req->required_capabilities = r.required_capabilities;
      req->priority = r.priority;
      req->position.x = r.x;
      req->position.y = r.y;
      req->position.z = r.z;
      req->value = static_cast<float>(r.value);
      req->service_time_s = static_cast<float>(r.service_time_s);
      req->commit_radius = static_cast<float>(r.commit_radius_m);                 // 2026-12-11：原本沒填（一直是 0）
      req->preempt_margin_pct = static_cast<std::uint8_t>(r.preempt_margin_pct);
      req->expires_sec = static_cast<float>(r.expires_s);
      req->role_index = r.role_index;
      req->role_count = r.role_count;
      req->optional = r.optional;
      req->all_or_nothing = r.all_or_nothing;
      req->skip_satisfies = r.skip_satisfies;
      req->precedence = r.precedence;
      req->sync_window_s = r.sync_window_s;
      req->distinct_agent_set = r.distinct_agent_set;
      req->fallback_template = r.fallback_template;
      req->spec = r.spec;
      req->event_type = rec->event_type;
      req->requires_approval = r.requires_approval ||
        std::find(approval_types.begin(), approval_types.end(), rec->event_type) != approval_types.end();
      const swarm_events::Evidence & ev = rec->evidence;
      req->evidence_uri = ev.evidence_uri.empty() ? ev.snapshot_uri : ev.evidence_uri;
      req->evidence_confidence = static_cast<float>(rec->confidence);
      req->snapshot_uri = ev.snapshot_uri;
      req->clip_uri = ev.clip_uri;
      req->camera_ids.assign(ev.cameras.begin(), ev.cameras.end());
      req->description = a.rule + " " + r.role;
      ri.has_fallback = !r.fallback_template.empty();
      const std::string event_id = a.event_id;
      const std::string role = r.role;
      inject_client_->async_send_request(req,
        [this, event_id, role, revision](rclcpp::Client<InjectTask>::SharedFuture f) {
          const auto res = f.get();
          onInjected(event_id, role, revision, *res);
        });
    }
  }

  void onInjected(const std::string & event_id, const std::string & role, std::uint16_t revision,
    const InjectTask::Response & res)
  {
    Injected & inj = injected_[event_id];
    RoleInj & ri = inj.roles[role];
    if (!res.accepted) {
      RCLCPP_WARN(get_logger(), "%s 角色 %s 注入被拒絕：%s", event_id.c_str(), role.c_str(), res.reason.c_str());
      handle(manager_->onDispatchResult(event_id, false, {}, "角色 " + role + " 注入被拒絕：" + res.reason, nowSec()));
      return;
    }
    ri.revision = std::max(ri.revision, revision);
    if (res.task_id != 0) {
      ri.task_id = res.task_id;
      task_role_[res.task_id] = {event_id, role};
    }
    RCLCPP_INFO(get_logger(), "%s 角色 %s rev %u → 任務 %llu%s", event_id.c_str(), role.c_str(), revision,
      static_cast<unsigned long long>(res.task_id), res.waiting_approval ? "（等核准）" : "");
    publishChanged();
    saveState();
  }

  // ================= 輸出、存檔 =================
  void flushLog()
  {
    const auto lines = manager_->takeLog();
    if (lines.empty()) {
      return;
    }
    std::ofstream file;
    if (!state_dir_.empty()) {
      file.open(state_dir_ + "/incidents.log", std::ios::app);
    }
    for (const auto & l : lines) {
      RCLCPP_INFO(get_logger(), "事件 %s", l.c_str());
      if (file) {
        file << l << "\n";
      }
    }
  }

  void publishChanged()
  {
    for (const auto & [id, r] : manager_->events()) {
      swarm_interfaces::msg::EventIncident m;
      m.event_id = r.event_id;
      m.event_type = r.event_type;
      m.state = swarm_events::stateName(r.state);
      m.reason = r.reason;
      m.rule = r.rule;
      m.incident_revision = r.incident_revision;
      m.plan_version = r.plan_version;
      m.confidence = static_cast<float>(r.confidence);
      m.evidence_score = static_cast<float>(r.s);
      m.position.x = r.x;
      m.position.y = r.y;
      m.position.z = r.z;
      m.radius_m = static_cast<float>(r.radius_m);
      m.zone = r.zone;
      m.track_id = r.track_id;
      m.sources.assign(r.sources.begin(), r.sources.end());
      m.detections = static_cast<std::uint32_t>(r.detections);
      m.parent = r.parent.empty() ? r.merged_into : r.parent;
      m.children = r.children;
      m.children.insert(m.children.end(), r.merged.begin(), r.merged.end());
      const auto inj = injected_.find(id);
      for (const auto & [role, st] : r.roles) {
        m.roles.push_back(role);
        m.role_states.push_back(swarm_events::roleStateName(st.state));
        std::uint64_t tid = 0;
        if (inj != injected_.end()) {
          const auto ri = inj->second.roles.find(role);
          tid = ri != inj->second.roles.end() ? ri->second.task_id : 0;
        }
        m.task_ids.push_back(tid);
      }
      // 內容變了才發（不看時間戳記）
      std::ostringstream sig;
      sig << m.state << "|" << m.reason << "|" << m.rule << "|" << m.incident_revision << "|" << m.plan_version << "|" <<
        std::lround(m.confidence * 100) << "|" << m.detections << "|" << m.children.size();
      for (std::size_t i = 0; i < m.roles.size(); ++i) {
        sig << "|" << m.roles[i] << ":" << m.role_states[i] << ":" << m.task_ids[i];
      }
      auto & last = published_[id];
      if (last == sig.str()) {
        continue;
      }
      last = sig.str();
      m.stamp = now();
      incidents_pub_->publish(m);
    }
  }

  void saveState()
  {
    if (state_dir_.empty()) {
      return;
    }
    YAML::Emitter e;
    e << YAML::BeginMap << YAML::Key << "manager" << YAML::Value << YAML::Literal << manager_->save();
    e << YAML::Key << "tasks" << YAML::Value << YAML::BeginSeq;
    for (const auto & [event_id, inj] : injected_) {
      for (const auto & [role, ri] : inj.roles) {
        e << YAML::Flow << YAML::BeginMap << YAML::Key << "event" << YAML::Value << event_id << YAML::Key << "rule" <<
          YAML::Value << inj.rule << YAML::Key << "role" << YAML::Value << role << YAML::Key << "task_id" <<
          YAML::Value << ri.task_id << YAML::Key << "revision" << YAML::Value << ri.revision << YAML::Key <<
          "has_fallback" << YAML::Value << ri.has_fallback << YAML::EndMap;
      }
    }
    e << YAML::EndSeq << YAML::EndMap;
    const std::string path = state_dir_ + "/event_manager_state.yaml";
    std::ofstream(path + ".tmp") << e.c_str() << "\n";
    std::rename((path + ".tmp").c_str(), path.c_str());
  }

  void loadState()
  {
    if (state_dir_.empty()) {
      return;
    }
    const std::string path = state_dir_ + "/event_manager_state.yaml";
    std::ifstream in(path);
    if (!in) {
      return;
    }
    try {
      const YAML::Node doc = YAML::LoadFile(path);
      if (doc["manager"]) {
        manager_->load(doc["manager"].as<std::string>());
      }
      if (doc["tasks"]) {
        for (const auto & t : doc["tasks"]) {
          const std::string ev = t["event"].as<std::string>();
          Injected & inj = injected_[ev];
          inj.rule = t["rule"].as<std::string>();
          RoleInj & ri = inj.roles[t["role"].as<std::string>()];
          ri.task_id = t["task_id"].as<std::uint64_t>();
          ri.revision = t["revision"].as<std::uint16_t>();
          ri.has_fallback = t["has_fallback"].as<bool>();
          if (ri.task_id != 0) {
            task_role_[ri.task_id] = {ev, t["role"].as<std::string>()};
          }
        }
      }
      RCLCPP_INFO(get_logger(), "讀回 %s：%zu 個開著的事件", path.c_str(), manager_->events().size());
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "讀不了 %s（%s）：從空的開始", path.c_str(), e.what());
    }
  }

  swarm_cbba::Registry registry_;
  swarm_cbba::Site site_;
  swarm_events::EventRules rules_;
  double zone_clearance_m_{swarm_events::kZoneClearance};
  std::unique_ptr<swarm_events::IncidentManager> manager_;
  bool auto_dispatch_{true};
  double retarget_m_{3.0};
  std::string state_dir_;
  std::map<std::string, Injected> injected_;
  std::set<std::uint64_t> closed_tasks_;                              // 結束的任務（task_closed）
  std::map<std::string, std::map<std::string, std::string>> held_;   // 事件 → 暫緩的角色 → 擋住它的「事件 角色」
  double station_separation_m_{swarm_events::kStationSeparation};
  std::map<std::uint64_t, std::pair<std::string, std::string>> task_role_;   // task_id → (事件, 角色)
  std::map<std::uint64_t, RoleState> assign_state_;
  // 到場保留（2026-11-25）：各角色任務最近一筆 assignments、各載具最近的狀態（agent_presence）
  struct SeenAgent
  {
    double x{0.0};
    double y{0.0};
    double age_s{0.0};      // 閘道發布時的 age
    double received{0.0};   // 本機收到的時刻
  };
  std::map<std::uint64_t, swarm_interfaces::msg::TaskAssignment> last_assignment_;
  std::map<std::uint16_t, SeenAgent> seen_;
  swarm_events::PresenceTracker presence_;
  rclcpp::Subscription<swarm_interfaces::msg::AgentPresences>::SharedPtr presence_sub_;
  std::set<std::string> fallback_seen_;
  std::set<std::string> orphan_seen_;
  std::set<std::uint64_t> cancelled_;        // 已經送過取消的任務
  std::map<std::string, std::string> published_;

  rclcpp::Service<ExpandIncident>::SharedPtr expand_srv_;
  rclcpp::Service<ValidateTaskSpec>::SharedPtr validate_srv_;
  rclcpp::Service<ResolveIncident>::SharedPtr resolve_srv_;
  rclcpp::Client<InjectTask>::SharedPtr inject_client_;
  rclcpp::Publisher<swarm_interfaces::msg::EventIncident>::SharedPtr incidents_pub_;
  rclcpp::Publisher<swarm_interfaces::msg::VlmRequest>::SharedPtr vlm_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr notice_pub_;
  rclcpp::Publisher<swarm_interfaces::msg::Task>::SharedPtr cancel_pub_;
  rclcpp::Subscription<swarm_interfaces::msg::Detection>::SharedPtr det_sub_;
  rclcpp::Subscription<swarm_interfaces::msg::IncidentState>::SharedPtr update_sub_;
  rclcpp::Subscription<swarm_interfaces::msg::Task>::SharedPtr closed_sub_;
  rclcpp::Subscription<swarm_interfaces::msg::TaskReport>::SharedPtr report_sub_;
  rclcpp::Subscription<swarm_interfaces::msg::TaskAssignments>::SharedPtr assign_sub_;
  rclcpp::Subscription<swarm_interfaces::msg::FallbackRequest>::SharedPtr fallback_sub_;
  rclcpp::Subscription<swarm_interfaces::msg::TaskOrphaned>::SharedPtr orphan_sub_;
  rclcpp::Subscription<swarm_interfaces::msg::VlmResult>::SharedPtr vlm_sub_;
  rclcpp::Subscription<swarm_interfaces::msg::ApprovalState>::SharedPtr approval_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<EventManagerNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("event_manager"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
