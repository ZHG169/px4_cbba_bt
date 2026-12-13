// 統一版 CBBA 節點（swarm_cbba）：無人機和機器狗跑同一支，agent_type 與能量模型由 params yaml 決定
//
// 2026-10-12 起照機器狗端（伯宇，spec v1.1 §2）的套件與介面：launch 給 namespace、話題用相對名稱、
// params yaml（config/cbba_uav.yaml、cbba_v60.yaml），BT 端不用改。核心與機間協定用 cbba_core（協定版本 2）。
//
// 機間（mesh）：UDP multicast，協定版本 4（2026-11-11；task_id 64 位元，見 cbba_core/doc/protocol.md、cbba_m0_contract.md）。
// 機內話題的 task_id 也是 uint64（swarm_interfaces，2026-11-11）
// 機內（DDS），話題在 /<namespace> 底下：
//   BT → CBBA   robot_state  (swarm_interfaces/RobotState)   位置（map ENU）、電量、mode；約 2 Hz
//               task_result  (swarm_interfaces/TaskResult)   任務結束時一次；success = false 交回競標池，
//                                                            reason 決定這台多久不再對它出價（PERMANENT 永久、PREEMPTED
//                                                            preempt_exclude_sec、其他 failure_exclude_sec）；TRANSIENT 另外累計
//                                                            失敗次數，之後對它的出價打折（成功率 1/(1+f)，2026-10-17）
//               new_task     (swarm_interfaces/Task)         本機發現的新任務（task_id 建立者要是自己）
//               cancel_task  (swarm_interfaces/Task)         取消任務（只看 task_id）：要是建立者或 cancel_authorities
//   CBBA → BT   current_task (swarm_interfaces/Task)         目前要執行的任務；task_id = 0 表示沒有任務
//               task_closed  (swarm_interfaces/Task)         任務結束（status DONE／CANCELLED），每個任務一次（2026-10-13，
//                                                            我們加的、狗端沒有）：無人機發布火警後懸停監控，等地面處置完成才走
//               task_announced (swarm_interfaces/Task)       全隊已知的任務，每個任務一次（2026-10-14，預設只有 agent_type = UAV
//                                                            才發，狗端沒有這個話題；參數 publish_announced 可以改，2026-11-09 給
//                                                            整合測試量狗的送達）：無人機的火點去重複要知道別台已經報過的火
//               task_orphaned (swarm_interfaces/TaskOrphaned) 孤兒任務（2026-10-17，我們加的；2026-11-14 介面 v2.0 起帶原因）：
//                                                            開著但 orphan_warn_sec 內沒有人得標（NO_WINNER）、全隊沒有能做的
//                                                            載具（NO_CAPABLE）、過期（EXPIRED）、執行端回報 E_PRECONDITION、
//                                                            optional 角色略過（O1～O3，閘道）。只通知（給地面站），不處理
//   偵測（2-1b M0 第 5 步，2026-11-14；機器人不自己建任務，偵測交給閘道的事件流程）：
//               detection    (swarm_interfaces/Detection)    偵測器 → CBBA：送給閘道（DETECTION 封包，等確認、沒確認就重送）；
//                                                            閘道斷線（gateway_timeout 3 s 沒聽到）時暫存，恢復後由舊到新送出
//               detections   (swarm_interfaces/Detection)    閘道才發：收到的新偵測（含閘道本機 detection 話題的），每筆一次
// 介面 v2.0（2026-11-14，2-1b M0 合約第四節）：Task 加 priority、platform、required_capabilities、group／role、floor、
// deadline_hard、release／expires（舊型任務填對應後的值）；TaskResult 加 failure_code（8 個 E_* → reason，
// cbba_core/failure_codes.hpp）、failed_capability（E_HW：這台拿掉這個能力，到 capability_restored 或重開為止）、findings_uri（只記 log）
//   CBBA → 測試、地面站
//               cbba_path    (std_msgs/UInt64MultiArray)     這台目前的路徑（bundle，依執行順序的 task_id），變動時發一次（2026-11-11 起 64 位元）
//                                                            （2026-10-27，我們加的）：current_task 只有路徑第一個，弱網測試要比對
//                                                            「每台分到幾個任務」才看得到後面的；BT 不用訂
//               cbba_tx      (std_msgs/UInt64MultiArray)     送出位元組的累計 [全部, 重傳, 轉送]，每 tx_stats_sec（0.2 s）發一次
//                                                            （2026-11-09，我們加的）：第 5 週的頻寬圖（每台 TX、重傳 TX）；BT 不用訂
//
// 參與出價（spec §2.3 規則 2、4）：robot_state 在 state_timeout 內有更新，而且 mode == AUTO。
//   MANUAL（平板接管）、ESTOP（急停）、沒有 robot_state 時對所有任務出價 0，手上的任務立刻釋放。
//   無人機的 robot_state 由 px4_state_bridge 發；mode 由正式 BT 決定（/uavN/bt_mode：起飛完成、BT 在控制 = AUTO，
//   被接管、PX4 失效保護、返航 = MANUAL，2026-10-17），備用 BT 時 bridge 自己判斷（在空中、起飛完成、offboard）。
//   participate = always（測試協商用）：一律參與，不訂閱 robot_state，位置與電量用參數 initial_position、battery。
//   participate = never（閘道，2-1b M0 第 4a 步，2026-11-12）：非競標的 CBBA 協定節點，不屬於任何載具平台
//   （AGENT_STATE 平台 0、能力 0，別台不把它算進能力統計，2026-11-13）。永遠不出價、不訂閱 robot_state，照常轉送、補發、記任務、
//   回完成確認；提供 service inject_task（InjectTask.srv，cbba_core/gateway.hpp：冪等、配版本 4 的 task_id），
//   發 assignments（TaskAssignments：開著的任務的得標者與正式指派）。閘道的機號要列進全隊的 cancel_authorities。
//   2026-11-25：assignments 帶最近一次正式指派的結束（TASK_RELEASE：誰、哪個版本、原因）；發 agent_presence
//   （各載具的位置與新鮮度，event_manager 確認「已到場」的載具還在現場）。載具結束已承擔的指派時送 TASK_RELEASE，
//   原因：BT 的失敗回報（releaseReasonOf）、robot_state 的 mode（平板接管、急停）、搶占、改版、過期
//
// 正式指派（流程在 cbba_core/assignment_manager.hpp）：同一任務連續 assign_hold 秒排第一就發 current_task，
// 不和 BT 握手（BT 的哨兵負責中斷舊的）。指派版本只在 CBBA 節點之間用（機間封包）：
// task_result 的 task_id 必須是目前 current_task 上的任務，版本由節點自己補上；不是就拒絕、任務狀態不變。
//
// 和 2026-10-09 版本（cbba_core 的 cbba_node）不同的地方：話題 assigned_task → current_task；
// RobotState 的飛行狀態欄位改成 mode；TaskResult 的 assignment_version 改成 reason；
// 拿掉 exec_state、assignment_request／response（握手）；assign_hold 0.6 → 0.4 s；vehicle_type → agent_type。
//
// 機號（agent_id）1～254：RobotState.agent_id 是 uint8。協定本身是 uint16（1～65534）。
// 返航點（只用在出價時估返航的耗電）：參數 home_position；沒給時用第一筆 robot_state 的位置。
//
// 程序鎖：啟動時對 <lock_dir>/agentN.lock 加 flock（不等待），拿不到就拒絕啟動，從啟動持有到程序結束。
// lock_dir 要在同一台機器的所有容器共用（docker 掛 /run/cbba，CBBA_LOCK_DIR），否則兩個容器各跑一個同機號的節點時鎖不到。
#include <execinfo.h>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int16.hpp>
#include <std_msgs/msg/u_int64_multi_array.hpp>
#include <swarm_interfaces/msg/agent_presences.hpp>
#include <swarm_interfaces/msg/approval_state.hpp>
#include <swarm_interfaces/msg/detection.hpp>
#include <swarm_interfaces/msg/fallback_request.hpp>
#include <swarm_interfaces/msg/incident_evidence.hpp>
#include <swarm_interfaces/msg/incident_state.hpp>
#include <swarm_interfaces/msg/incident_update.hpp>
#include <swarm_interfaces/msg/robot_state.hpp>
#include <swarm_interfaces/msg/task_report.hpp>
#include <swarm_interfaces/msg/task.hpp>
#include <swarm_interfaces/msg/task_assignments.hpp>
#include <swarm_interfaces/msg/task_orphaned.hpp>
#include <swarm_interfaces/msg/task_progress.hpp>
#include <swarm_interfaces/msg/task_result.hpp>
#include <swarm_interfaces/msg/teammates.hpp>
#include <swarm_interfaces/srv/approve_task.hpp>
#include <swarm_interfaces/srv/inject_task.hpp>
#include <swarm_interfaces/srv/restore_capability.hpp>

#include "cbba_core/assignment_manager.hpp"
#include "cbba_core/capabilities.hpp"
#include "cbba_core/cbba_comm.hpp"
#include "cbba_core/energy_model.hpp"
#include "cbba_core/failure_codes.hpp"
#include "cbba_core/approval.hpp"
#include "cbba_core/gateway.hpp"
#include "cbba_core/udp_link.hpp"
#include "swarm_cbba/registry.hpp"
#include "swarm_cbba/spec_compose.hpp"
#include "swarm_cbba/spec_validator.hpp"
#include "swarm_cbba/spec_gates.hpp"

namespace cbba_core
{

namespace
{
using RobotStateMsg = swarm_interfaces::msg::RobotState;
using TaskMsg = swarm_interfaces::msg::Task;
using TaskResultMsg = swarm_interfaces::msg::TaskResult;
using TaskOrphanedMsg = swarm_interfaces::msg::TaskOrphaned;
using DetectionMsg = swarm_interfaces::msg::Detection;
using AssignmentsMsg = swarm_interfaces::msg::TaskAssignments;
using PresencesMsg = swarm_interfaces::msg::AgentPresences;
using InjectTaskSrv = swarm_interfaces::srv::InjectTask;
using ApproveTaskSrv = swarm_interfaces::srv::ApproveTask;
using RestoreCapabilitySrv = swarm_interfaces::srv::RestoreCapability;
using ApprovalStateMsg = swarm_interfaces::msg::ApprovalState;
using TaskReportMsg = swarm_interfaces::msg::TaskReport;
using IncidentEvidenceMsg = swarm_interfaces::msg::IncidentEvidence;
using TaskProgressMsg = swarm_interfaces::msg::TaskProgress;
using TeammatesMsg = swarm_interfaces::msg::Teammates;
using TeammateMsg = swarm_interfaces::msg::Teammate;
using StepGateMsg = swarm_interfaces::msg::StepGate;
using IncidentUpdateMsg = swarm_interfaces::msg::IncidentUpdate;
using IncidentStateMsg = swarm_interfaces::msg::IncidentState;
using FallbackRequestMsg = swarm_interfaces::msg::FallbackRequest;

std::string envOr(const char * name, const std::string & fallback)
{
  const char * v = std::getenv(name);
  return v != nullptr && *v != '\0' ? v : fallback;
}

// 系統時鐘（秒），各機對時
double wallNow()
{
  using namespace std::chrono;
  return duration<double>(system_clock::now().time_since_epoch()).count();
}

builtin_interfaces::msg::Time toRosTime(double t)
{
  builtin_interfaces::msg::Time out;
  const double sec = std::floor(t);
  out.sec = static_cast<std::int32_t>(sec);
  out.nanosec = static_cast<std::uint32_t>((t - sec) * 1e9);
  return out;
}

double fromRosTime(const builtin_interfaces::msg::Time & t)
{
  return t.sec + t.nanosec * 1e-9;
}

Vec3 toVec(const std::vector<double> & v, const char * name)
{
  if (v.size() != 3) {
    throw std::invalid_argument(std::string(name) + " needs 3 values");
  }
  return {v[0], v[1], v[2]};
}

// 預設的鎖目錄：CBBA_LOCK_DIR → $XDG_RUNTIME_DIR/cbba → /tmp/cbba（都是重開機就清掉的地方）
std::string defaultLockDir()
{
  const std::string env = envOr("CBBA_LOCK_DIR", "");
  if (!env.empty()) {
    return env;
  }
  const std::string runtime = envOr("XDG_RUNTIME_DIR", "");
  return runtime.empty() ? "/tmp/cbba" : runtime + "/cbba";
}

TaskMsg toMsg(const Task & t)
{
  TaskMsg m;
  m.task_id = t.id;
  m.type = static_cast<std::uint8_t>(t.type);
  m.position.x = t.position.x;
  m.position.y = t.position.y;
  m.position.z = t.position.z;
  m.created = toRosTime(t.created);
  // 沒有期限的任務送 0（和 new_task、InjectTask 的「0 = 沒有」一致）；核心裡的 300 s 只是佔位，出價不用它（M1）
  m.deadline_sec = t.explicit_deadline ? static_cast<float>(t.deadline_sec) : 0.0F;
  m.value = static_cast<float>(t.value);
  m.duration_sec = static_cast<float>(t.duration_sec);
  m.status = static_cast<std::uint8_t>(t.status);
  m.status_stamp = toRosTime(t.status_stamp);
  m.revision = t.revision;
  // 介面 v2.0（2026-11-14）：舊型任務填對應後的值（capabilities.hpp 的 effective*、types.hpp 的 priorityLevel）
  m.priority = priorityLevel(t);
  m.platform = effectivePlatform(t);
  m.required_capabilities = capabilityNames(effectiveRequiredCaps(t));
  m.group_id = t.ext.group_id;
  m.role_index = t.ext.role_index;
  m.role_count = t.ext.role_count;
  m.optional = t.ext.optional;
  m.floor = t.ext.floor;
  m.deadline_hard = t.ext.deadline_hard;
  if (t.ext.release > 0.0) {
    m.release = toRosTime(t.ext.release);
  }
  if (t.ext.expires > 0.0) {
    m.expires = toRosTime(t.ext.expires);
  }
  return m;
}

const char * orphanReasonName(std::uint8_t r)
{
  switch (r) {
    case TaskOrphanedMsg::NO_WINNER: return "NO_WINNER";
    case TaskOrphanedMsg::NO_CAPABLE: return "NO_CAPABLE";
    case TaskOrphanedMsg::EXPIRED: return "EXPIRED";
    case TaskOrphanedMsg::PRECONDITION: return "PRECONDITION";
    case TaskOrphanedMsg::OPTIONAL_NO_CAPABLE: return "OPTIONAL_NO_CAPABLE";
    case TaskOrphanedMsg::OPTIONAL_UNASSIGNED: return "OPTIONAL_UNASSIGNED";
    case TaskOrphanedMsg::OPTIONAL_GROUP_DONE: return "OPTIONAL_GROUP_DONE";
    case TaskOrphanedMsg::GROUP_INCOMPLETE: return "GROUP_INCOMPLETE";
    case TaskOrphanedMsg::GROUP_BROKEN: return "GROUP_BROKEN";
  }
  return "?";
}

std::uint8_t orphanReasonOf(OptionalDrop d)
{
  switch (d) {
    case OptionalDrop::NO_CAPABLE: return TaskOrphanedMsg::OPTIONAL_NO_CAPABLE;
    case OptionalDrop::UNASSIGNED: return TaskOrphanedMsg::OPTIONAL_UNASSIGNED;
    case OptionalDrop::GROUP_DONE: return TaskOrphanedMsg::OPTIONAL_GROUP_DONE;
  }
  return TaskOrphanedMsg::OPTIONAL_GROUP_DONE;
}

// BT 的失敗回報 → TASK_RELEASE 的原因（2026-11-25，事件狀態確認）：閘道依它決定事件要不要保留「已到場」
ReleaseReason releaseReasonOf(const TaskResultMsg & msg, std::uint8_t reason)
{
  const auto has = [&msg](const char * word) {return msg.detail.find(word) != std::string::npos;};
  if (msg.failure_code == "E_LOW_BATTERY" || has("BATTERY")) {
    return ReleaseReason::BATTERY_LOW;
  }
  if (msg.failure_code == "E_SAFETY_STOP" || has("EMERGENCY") || has("ESTOP") || has("FAILSAFE")) {
    return ReleaseReason::EMERGENCY_STOP;
  }
  if (reason == TaskResultMsg::PREEMPTED) {
    // 介面：PREEMPTED 是被平板搶走（PREEMPTED_BY_MANUAL）；備用 BT 的路過發現火警（FIRE_FOUND）才是被別的任務搶走
    return has("FIRE_FOUND") ? ReleaseReason::PREEMPTED : ReleaseReason::MANUAL_TAKEOVER;
  }
  if (reason == TaskResultMsg::STOPPED) {
    return ReleaseReason::UNKNOWN;   // 載具本身停了（操作員停止、關機、逾時…）：閘道短暫保留，靠位置與新鮮度判斷
  }
  return ReleaseReason::EXECUTION_FAILED;
}

const char * reasonName(std::uint8_t r)
{
  switch (r) {
    case TaskResultMsg::NONE: return "NONE";
    case TaskResultMsg::PERMANENT: return "PERMANENT";
    case TaskResultMsg::TRANSIENT: return "TRANSIENT";
    case TaskResultMsg::PREEMPTED: return "PREEMPTED";
    case TaskResultMsg::STOPPED: return "STOPPED";
  }
  return "?";
}

const char * modeName(std::uint8_t m)
{
  switch (m) {
    case RobotStateMsg::AUTO: return "AUTO";
    case RobotStateMsg::MANUAL: return "MANUAL";
    case RobotStateMsg::ESTOP: return "ESTOP";
  }
  return "?";
}
}  // namespace

class CbbaNode : public rclcpp::Node
{
public:
  CbbaNode()
  : Node("cbba_node")
  {
    // ---------- 載具 ----------
    const int agent_id = declare_parameter<int>("agent_id", std::stoi(envOr("AGENT_ID", "50")));
    if (agent_id < 1 || agent_id > 254) {
      throw std::invalid_argument("agent_id must be 1~254 (0 is reserved for \"nobody\")");
    }
    const std::string agent_type = declare_parameter<std::string>("agent_type", "UGV");
    if (agent_type != "UAV" && agent_type != "UGV") {
      throw std::invalid_argument("agent_type must be UAV or UGV");
    }
    const bool uav = agent_type == "UAV";
    agent_id_ = static_cast<AgentId>(agent_id);
    const std::string lock_dir = declare_parameter<std::string>("lock_dir", defaultLockDir());
    acquireLock(lock_dir, agent_id);
    // 世代（協定版本 4，2026-11-11）：存在 <state_dir>/epoch_<機號>，每次啟動 + 1 再寫回。程序鎖保證同一台機器只有一個人在改。
    // state_dir 預設 CBBA_STATE_DIR，沒設時和程序鎖同一個目錄（docker：主機的 /tmp/cbba_locks，主機重開機會清掉，
    // 模擬時全隊一起重開所以沒關係）。實機的閘道要設成不會被清掉的目錄，並設 epoch_required = true
    const std::string state_dir = declare_parameter<std::string>("state_dir", envOr("CBBA_STATE_DIR", lock_dir));
    const bool epoch_required = declare_parameter<bool>("epoch_required", false);
    epoch_ = loadEpoch(state_dir, agent_id, epoch_required);
    // 空字串＝相對名稱，由 launch 的 namespace 決定（/v60/current_task …）；給了就是 /<ns>/…
    const std::string ns = declare_parameter<std::string>("ns", "");
    const auto topic = [&ns](const char * name) {
        return ns.empty() ? std::string(name) : "/" + ns + "/" + name;
      };

    participate_ = declare_parameter<std::string>("participate", "state");
    if (participate_ != "state" && participate_ != "always" && participate_ != "never") {
      throw std::invalid_argument("participate must be state, always or never");
    }
    const bool gateway = participate_ == "never";
    state_timeout_ = declare_parameter<double>("state_timeout", 1.5);
    // AIR_RECON 的 z 低於巡檢高度時抬到巡檢高度（地面處置任務不改）
    recon_altitude_ = declare_parameter<double>("recon_altitude", 5.0);
    // 失敗（reason 不是 PERMANENT）後多久不再對同一個任務出價（spec §2.3 規則 3）
    failure_exclude_sec_ = declare_parameter<double>("failure_exclude_sec", 60.0);
    // 孤兒任務：開著但這麼久沒有人得標就警告（0 = 不檢查）。全隊能做的都被永久排除（PERMANENT）、不在 AUTO 或失聯時，
    // CBBA 不會有任何訊號，期限又是軟限制，地面站不會知道（2026-10-17，宜臻的實作說明）
    orphan_warn_sec_ = declare_parameter<double>("orphan_warn_sec", 30.0);
    // 全隊沒有能做的載具（平台、能力不符）持續這麼久就報孤兒任務 NO_CAPABLE（介面 v2.0，2026-11-14）。
    // 不用 orphan_warn_sec 那麼久（沒有載具時等多久都不會有人接），但剛啟動、鄰居的 AGENT_STATE 還沒到時不能誤報：
    // 預設 3 s ≈ lost_timeout 1.5 s ＋ 幾個 AGENT_STATE 週期。0 = 不檢查（orphan_warn_sec 照常）
    orphan_no_capable_sec_ = declare_parameter<double>("orphan_no_capable_sec", 3.0);
    // task_announced 要不要發（2026-11-09）：預設只有無人機發（火點去重複），狗的 cbba_node 照舊沒有這個話題。
    // 整合測試（itest comm／loss --dogs）給狗 true，才量得到「狗知道幾個任務」（送達）；真的狗不用設
    const bool publish_announced = declare_parameter<bool>("publish_announced", uav);
    // PREEMPTED（被接管 PREEMPTED_BY_MANUAL；無人機的備用 BT 路過發現火警 FIRE_FOUND）的排除時間，預設和
    // failure_exclude_sec 一樣。cbba_v60.yaml、cbba_uav.yaml 設 5 s（2026-10-17）：只擋「回報先到、mode = MANUAL 晚到」的
    // 空檔；接管期間靠 MANUAL 不出價，做完回到 AUTO 就能接回（任務還沒人接時）
    preempt_exclude_sec_ = declare_parameter<double>("preempt_exclude_sec", failure_exclude_sec_);

    AgentState s;
    s.id = agent_id_;
    s.type = uav ? AgentType::UAV : AgentType::UGV;
    if (uav) {
      // 和無人機 BT 的預設一致（uav_px4_bt/config/uav_bt.yaml 的 cruise_speed 0.5，2026-11-15）；
      // 原本 5.0（PX4 的 MPC_XY_CRUISE），但 BT 實際飛 0.5，出價估的時間會差 10 倍。cbba_uav.sh、itest 用 -p 給實際的速度
      s.cruise_speed = 0.5;
    } else {
      // 狗的能量模型是佔位值（未校正）：步行約 1 m/s；續航、耗電要用狗的實測資料換掉（見 cbba_core/doc/ugv_tuning.md）
      s.safety_reserve = 20.0;
      s.energy_per_meter = 0.1;
      s.hover_energy_per_sec = 0.05;
      s.cruise_speed = 1.0;
    }
    s.position = toVec(declare_parameter<std::vector<double>>(
        "initial_position", {0.0, 0.0, 0.0}), "initial_position");
    s.home = s.position;
    // 返航點（2026-11-22）：有給就固定用它（起降板、充電樁）；沒給才用第一筆 robot_state 的位置。
    // 原本只用第一筆：節點在外面重開時返航點變成重開的地方，返航耗電估錯、出價偏低（itest group 場景三發現）
    const auto home = declare_parameter<std::vector<double>>("home_position", std::vector<double>{});
    if (!home.empty()) {
      s.home = toVec(home, "home_position");
      home_fixed_ = true;
    }
    s.battery = declare_parameter<double>("battery", 100.0);
    s.safety_reserve = declare_parameter<double>("safety_reserve", s.safety_reserve);
    s.must_return = declare_parameter<bool>("must_return", s.must_return);   // 有註冊表時預設照 platforms.yaml
    s.energy_per_meter = declare_parameter<double>("energy_per_meter", s.energy_per_meter);
    s.hover_energy_per_sec = declare_parameter<double>("hover_energy_per_sec", s.hover_energy_per_sec);
    s.cruise_speed = declare_parameter<double>("cruise_speed", s.cruise_speed);
    // 續航換算的能量模型（M1，2026-11-15）：endurance_s > 0 時，每秒耗電 = 100 / endurance_s、每公尺 = 每秒 / cruise_speed
    //（多旋翼依時間耗電；原本 cbba_uav.sh 從 SIM_BAT_DRAIN 算好再用 -p 傳，搬到這裡實機不經腳本也對）。
    // 預設：無人機 900 s（2-1b 的續航、SITL 的模擬電池），狗 0（照每公尺、每秒的參數）。
    // energy_per_meter、hover_energy_per_sec 有明確給（命令列、params 檔）時以它們為準
    const double endurance = declare_parameter<double>("endurance_s", uav ? 900.0 : 0.0);
    {
      const auto & given = get_node_parameters_interface()->get_parameter_overrides();
      const bool explicit_energy = given.count("energy_per_meter") > 0 || given.count("hover_energy_per_sec") > 0;
      if (endurance > 0.0 && !explicit_energy) {
        const EnduranceEnergy e = energyFromEndurance(endurance, s.cruise_speed);
        s.hover_energy_per_sec = e.hover_energy_per_sec;
        s.energy_per_meter = e.energy_per_meter;
      }
      RCLCPP_INFO(get_logger(), "能量模型：每公尺 %.4f %%、每秒 %.4f %%（%s）、存量 %.0f %%、速度 %.2f m/s",
        s.energy_per_meter, s.hover_energy_per_sec,
        endurance > 0.0 && !explicit_energy ? ("續航 " + std::to_string(static_cast<int>(endurance)) + " s 換算").c_str() :
        "參數", s.safety_reserve, s.cruise_speed);
    }
    // 能力標籤（2-1b M0 合約第一節，2026-11-11）：之後從 fleet.yaml 讀；空 = 依 agent_type 的預設
    // （UAV：mobility_air、rgb_camera；UGV：mobility_ground、rgb_camera），和原本的相容表結果相同
    const auto cap_names = declare_parameter<std::vector<std::string>>(
        "capabilities", std::vector<std::string>{});
    std::string bad_cap;
    const auto caps = parseCapabilities(cap_names, &bad_cap);
    if (!caps) {
      throw std::invalid_argument("capabilities: unknown capability \"" + bad_cap + "\"");
    }
    s.capabilities = *caps;
    // 2-1b 註冊表（2026-11-14，<repo>/registry）：給了就從 fleet.yaml 讀自己的平台與能力（取代 capabilities 參數），
    // 閘道的機號從 fleet.yaml 的 gateways；tools.yaml 的位元位置要和這版程式一致，否則拒絕啟動。空 = 不用註冊表（照參數）
    const std::string registry_dir = declare_parameter<std::string>("registry_dir", envOr("CBBA_REGISTRY_DIR", ""));
    std::optional<swarm_cbba::Registry> registry;
    // bundle 上限的預設依平台（和 platforms.yaml 一樣：UAV 2、狗 5）；有註冊表時用它的 max_bundle（M1 1d，2026-11-15）
    std::size_t platform_bundle = uav ? 2 : 5;
    if (!registry_dir.empty()) {
      registry = swarm_cbba::loadRegistry(registry_dir);   // 讀不到、格式不對：丟例外，拒絕啟動
      const auto errors = swarm_cbba::checkRegistry(*registry);
      for (const auto & e : errors) {
        RCLCPP_ERROR(get_logger(), "註冊表：%s", e.c_str());
      }
      if (!errors.empty()) {
        throw std::runtime_error("registry " + registry_dir + " has " + std::to_string(errors.size()) + " error(s)");
      }
      for (const auto & name : swarm_cbba::unknownTools(*registry)) {
        RCLCPP_WARN(get_logger(), "註冊表的能力 %s 這版程式不認得（註冊表比程式新）：宣告了也用不到", name.c_str());
      }
      const swarm_cbba::RobotEntry * me = registry->robot(static_cast<AgentId>(agent_id));
      if (gateway) {
        const bool listed = std::any_of(registry->gateways.begin(), registry->gateways.end(),
          [agent_id](const swarm_cbba::GatewayEntry & g) {return g.id == agent_id;});
        if (!listed) {
          RCLCPP_WARN(get_logger(), "註冊表：閘道機號 %d 不在 fleet.yaml 的 gateways", agent_id);
        }
      } else if (me == nullptr) {
        RCLCPP_WARN(get_logger(), "註冊表：機號 %d 不在 fleet.yaml，平台與能力照參數", agent_id);
      } else {
        const swarm_cbba::PlatformEntry * platform = registry->platform(me->platform);
        if (platform->code != platformOf(s.type)) {
          throw std::invalid_argument("registry: agent " + std::to_string(agent_id) + " is platform " +
            me->platform + " in fleet.yaml, but agent_type is " + agent_type);
        }
        if (!cap_names.empty()) {
          RCLCPP_WARN(get_logger(), "註冊表：capabilities 參數不用，改用 fleet.yaml 的 %s", me->name.c_str());
        }
        // 不認得的（註冊表比程式新）略過；其他在 checkRegistry 已經檢查過
        std::vector<std::string> known;
        for (const auto & c : me->capabilities) {
          if (capabilityFromName(c)) {
            known.push_back(c);
          }
        }
        s.capabilities = parseCapabilities(known).value_or(0);
        if (s.capabilities == 0) {
          RCLCPP_WARN(get_logger(), "註冊表：%s 沒有宣告能力，依 agent_type 用預設", me->name.c_str());
        }
        RCLCPP_INFO(get_logger(), "註冊表 %s：%s（%s），能力 %s", registry_dir.c_str(), me->name.c_str(),
          me->platform.c_str(), capabilitiesToString(availableCaps(s)).c_str());
        applyPlatform(*platform, s);
        platform_bundle = platform->max_bundle;
        s.floor = me->floor;   // 任務欄位補齊 05（2026-11-18）：所在樓層、高度上限
        s.max_altitude = me->limits.max_altitude_m.value_or(0.0);
      }
    }
    // 樓層、高度上限（zones.hpp 的 WRONG_FLOOR、ALTITUDE_LIMIT）：註冊表的 fleet.yaml，明確給參數時用參數；0 = 不知道／沒有
    {
      const int floor = declare_parameter<int>("floor", s.floor);
      if (floor < 0 || floor > 255) {
        throw std::invalid_argument("floor must be 0~255 (0 = unknown)");
      }
      s.floor = static_cast<std::uint8_t>(floor);
      s.max_altitude = declare_parameter<double>("max_altitude_m", s.max_altitude);
    }

    // 區域註冊表（任務欄位補齊 05，2026-11-18）：site-config/<site>/zones.geojson，全隊讀同一份。空 = 不檢查區域
    const std::string site_dir = declare_parameter<std::string>("site_dir", envOr("CBBA_SITE_DIR", ""));
    std::shared_ptr<const ZoneRegistry> zones;
    if (!site_dir.empty()) {
      const swarm_cbba::Site site = swarm_cbba::loadSite(site_dir);   // 讀不到、格式不對：丟例外，拒絕啟動
      if (registry) {
        const auto errors = swarm_cbba::checkSite(site, *registry);
        for (const auto & e : errors) {
          RCLCPP_ERROR(get_logger(), "場域設定：%s", e.c_str());
        }
        if (!errors.empty()) {
          throw std::runtime_error("site " + site_dir + " has " + std::to_string(errors.size()) + " error(s)");
        }
      }
      zones = std::make_shared<const ZoneRegistry>(swarm_cbba::toZoneRegistry(site, registry ? &*registry : nullptr));
      site_ = site;   // 閘道的 TaskSpec 檢查用（位置、設備實例）
      RCLCPP_INFO(get_logger(), "區域註冊表 %s：版本 %u、%zu 個區域、%zu 個政策；樓層 %u、高度上限 %.1f m",
        site_dir.c_str(), static_cast<unsigned>(zones->version), zones->zones.size(), zones->policies.size(),
        static_cast<unsigned>(s.floor), s.max_altitude);
      if (zones->version == 0) {
        RCLCPP_WARN(get_logger(), "zones.geojson 沒有 version：任務帶的區域註冊表版本比不出差異");
      }
    }

    // ---------- 出價、協定、UDP ----------
    ScoringParams scoring;
    scoring.zones = zones;
    // 出價：時間折扣報酬（TDR，M1，2026-11-15；cbba_core/doc/formula/tdr_design.md）。全隊要一樣
    //   energy_weight：用掉全部可用電量相當於少多少分；half_life_by_priority：任務沒帶 half_life 時 P0～P3 的預設（秒，0 = 不打折）
    scoring.energy_weight = declare_parameter<double>("energy_weight", scoring.energy_weight);
    {
      const auto hl = declare_parameter<std::vector<double>>("half_life_by_priority",
          std::vector<double>(scoring.half_life_by_priority.begin(), scoring.half_life_by_priority.end()));
      if (hl.size() != 4) {
        throw std::invalid_argument("half_life_by_priority needs 4 values (P0..P3)");
      }
      for (std::size_t p = 0; p < 4; ++p) {
        scoring.half_life_by_priority[p] = hl[p];
      }
    }
    scoring.max_bundle = static_cast<std::size_t>(
      declare_parameter<int>("max_bundle", static_cast<int>(platform_bundle)));
    if (registry && scoring.max_bundle != platform_bundle) {
      RCLCPP_WARN(get_logger(), "註冊表：max_bundle 用參數的 %zu（platforms.yaml 是 %zu）", scoring.max_bundle, platform_bundle);
    }
    // 同一個任務 TRANSIENT 失敗到這個次數就永久不出價；0 = 不啟用（只靠成功率打折）
    scoring.max_failures = declare_parameter<int>("max_failures", scoring.max_failures);

    CommConfig comm;
    comm.lost_timeout = declare_parameter<double>("lost_timeout", comm.lost_timeout);
    // 失聯接手：持有者失聯後多久撤銷它已接受的任務、重新競標，依優先級 P0～P3（2026-11-13；P0 寧可重複、P2／P3 寧可等）。
    // 全隊要一樣。舊參數 takeover_fire（= P0）、takeover_patrol（= P1～P3）保留相容：takeover_by_priority 的預設由它們來
    const double fire = declare_parameter<double>("takeover_fire", comm.takeover_by_priority[0]);
    const double patrol = declare_parameter<double>("takeover_patrol", comm.takeover_by_priority[3]);
    std::vector<double> by_priority{fire, comm.takeover_by_priority[1], patrol, patrol};
    if (patrol != comm.takeover_by_priority[3]) {
      by_priority[1] = patrol;   // 只給舊的巡檢時限：P1～P3 都用它（和原本「火警以外都是 takeover_patrol」一樣）
    }
    by_priority = declare_parameter<std::vector<double>>("takeover_by_priority", by_priority);
    if (by_priority.size() != 4) {
      throw std::invalid_argument("takeover_by_priority needs 4 values (P0..P3)");
    }
    for (std::size_t p = 0; p < 4; ++p) {
      comm.takeover_by_priority[p] = by_priority[p];
    }
    comm.max_packet = static_cast<std::size_t>(
      declare_parameter<int>("max_packet", static_cast<int>(comm.max_packet)));
    // 補發（協定版本 3，cbba_core/doc/protocol_v3_sync.md）：摘要比對 → 缺口請求 → 限速的分批回覆
    comm.repair_rate = declare_parameter<double>("repair_rate", comm.repair_rate);
    comm.push_recent_sec = declare_parameter<double>("push_recent_sec", comm.push_recent_sec);
    comm.gap_request_gap = declare_parameter<double>("gap_request_gap", comm.gap_request_gap);
    comm.digest_period = declare_parameter<double>("digest_period", comm.digest_period);
    comm.resend_gap = declare_parameter<double>("resend_gap", comm.resend_gap);
    // 完成確認：沒收齊確認時的重送間隔、次數（2026-11-04 開成參數，第 5 週量弱網的完成確認時間用；全隊應該一樣）
    comm.completion_retry = declare_parameter<double>("completion_retry", comm.completion_retry);
    comm.completion_max = declare_parameter<int>("completion_max", comm.completion_max);
    stats_log_sec_ = declare_parameter<double>("stats_log_sec", stats_log_sec_);
    // 除了建立者，可以取消任務的機號（授權的管理端）。全隊要一樣，收到 TASK_CLOSE 時也用它檢查
    for (const auto id : declare_parameter<std::vector<std::int64_t>>(
        "cancel_authorities", std::vector<std::int64_t>{}))
    {
      if (id < 1 || id > 65534) {
        throw std::invalid_argument("cancel_authorities must be agent ids 1~65534");
      }
      comm.cancel_authorities.push_back(static_cast<AgentId>(id));
    }
    comm.epoch = epoch_;
    comm.gateway = gateway;   // 非競標的協定節點：AGENT_STATE 平台 0、能力 0，不列入能力統計
    // 偵測送閘道（2-1b M0 第 5 步，2026-11-14）：閘道的機號（多跳時判斷閘道在不在線；直接聽得到的閘道不用列也認得）、
    // 多久沒聽到閘道算斷線（斷線時偵測只暫存）、暫存上限、合併半徑、沒確認的重送間隔、每秒最多送幾則
    for (const auto id : declare_parameter<std::vector<std::int64_t>>("gateways", std::vector<std::int64_t>{200})) {
      if (id < 1 || id > 65534) {
        throw std::invalid_argument("gateways must be agent ids 1~65534");
      }
      comm.gateways.push_back(static_cast<AgentId>(id));
    }
    if (registry && !registry->gateways.empty()) {   // 有註冊表時以 fleet.yaml 為準
      comm.gateways.clear();
      for (const auto & g : registry->gateways) {
        comm.gateways.push_back(g.id);
      }
    }
    comm.gateway_timeout = declare_parameter<double>("gateway_timeout", comm.gateway_timeout);
    // 移動目標的改版（任務欄位補齊 04，2026-11-17）：只動位置、位移 < 這個值（m）不重新評估（得標者照舊）；0 = 一律重新評估。全隊要一樣
    comm.retarget_threshold = declare_parameter<double>("retarget_threshold_m", comm.retarget_threshold);
    // 協同出價（任務欄位補齊 09，2026-11-18，cbba_core/doc/cb4_design.md「協同出價」）：依賴的角色等前置角色的里程碑、
    // 會合的角色等隊友，出價時當成等待。別台的預估到達用它平台的速度（platform_speed：[uav, quadruped] m/s；
    // 有註冊表時用 platforms.yaml 的 cruise_speed）。全隊要一樣
    comm.coop_bidding = declare_parameter<bool>("coop_bidding", comm.coop_bidding);
    comm.coop_eta_tolerance = declare_parameter<double>("coop_eta_tolerance", comm.coop_eta_tolerance);
    if (registry) {
      for (const auto & p : registry->platforms) {
        if (p.code < comm.platform_speed.size() && p.cruise_speed > 0.0) {
          comm.platform_speed[p.code] = p.cruise_speed;
        }
      }
    }
    {
      const auto speeds = declare_parameter<std::vector<double>>("platform_speed",
          std::vector<double>{comm.platform_speed[1], comm.platform_speed[2]});
      if (speeds.size() != 2) {
        throw std::invalid_argument("platform_speed needs 2 values (uav, quadruped)");
      }
      comm.platform_speed[1] = speeds[0];
      comm.platform_speed[2] = speeds[1];
    }
    // 時鐘偏差（任務欄位補齊 06，cbba_core/doc/protocol.md 第九節）：鄰居的時鐘和本機差超過這個值（秒）就告警；0 = 不檢查
    comm.clock_skew_warn = declare_parameter<double>("clock_skew_warn", comm.clock_skew_warn);
    // 簽章（任務欄位補齊 13，2026-11-18；cbba_core/wire_signature.hpp）：none（= off，預設；命令列寫 off 會被 YAML 當成
    // false，所以用 none 或 'off'）／sign（過渡：自己的簽、沒簽章的照收）／
    // require（沒簽章、驗不過的丟掉、不轉送）。金鑰檔一行一把「機號 key_id 十六進位金鑰」（# 開頭是註解；全隊同一份，
    // HMAC 是 PoC：知道金鑰的都能假冒，正式部署換 Ed25519）；金鑰檔不要放進 repo
    {
      const std::string mode = declare_parameter<std::string>("security_mode", "none");
      if (mode == "off" || mode == "none") {
        comm.security.mode = SecurityConfig::Mode::OFF;
      } else if (mode == "sign") {
        comm.security.mode = SecurityConfig::Mode::SIGN;
      } else if (mode == "require") {
        comm.security.mode = SecurityConfig::Mode::REQUIRE;
      } else {
        throw std::invalid_argument("security_mode must be none (off), sign or require");
      }
      const std::string keys_file = declare_parameter<std::string>("security_keys_file", envOr("CBBA_SECURITY_KEYS", ""));
      comm.security.sign_key_id = static_cast<std::uint16_t>(declare_parameter<int>("security_sign_key_id", 0));
      for (const auto id : declare_parameter<std::vector<std::int64_t>>("task_issuers", std::vector<std::int64_t>{})) {
        if (id < 1 || id > 65534) {
          throw std::invalid_argument("task_issuers must be agent ids 1~65534");
        }
        comm.security.task_issuers.insert(static_cast<AgentId>(id));
      }
      if (comm.security.mode != SecurityConfig::Mode::OFF) {
        comm.security.keys = loadSecurityKeys(keys_file);   // 讀不到、格式不對：丟例外，拒絕啟動
        const bool mine = std::any_of(comm.security.keys.begin(), comm.security.keys.end(),
            [agent_id, &comm](const SecurityConfig::Key & k) {
              return k.agent == agent_id && (comm.security.sign_key_id == 0 || k.key_id == comm.security.sign_key_id);
            });
        if (!mine) {
          throw std::runtime_error("security_keys_file " + keys_file + " has no signing key for agent " +
                  std::to_string(agent_id));
        }
        std::string issuers;
        for (const AgentId a : comm.security.task_issuers) {
          issuers += (issuers.empty() ? "" : ",") + std::to_string(a);
        }
        RCLCPP_INFO(get_logger(), "簽章：%s，金鑰 %zu 把（%s），可以建任務的 %s", mode.c_str(), comm.security.keys.size(),
          keys_file.c_str(), issuers.empty() ? "有金鑰的都可以" : issuers.c_str());
      }
    }
    comm.detection.capacity = static_cast<std::size_t>(
      declare_parameter<int>("detection_buffer", static_cast<int>(comm.detection.capacity)));
    comm.detection.merge_radius = declare_parameter<double>("detection_merge_radius", comm.detection.merge_radius);
    comm.detection.retry = declare_parameter<double>("detection_retry", comm.detection.retry);
    comm.detection.rate = declare_parameter<double>("detection_rate", comm.detection.rate);

    UdpConfig udp;
    udp.group = declare_parameter<std::string>("udp_group", udp.group);
    udp.port = static_cast<std::uint16_t>(declare_parameter<int>("udp_port", udp.port));
    udp.interface_ip = declare_parameter<std::string>("mesh_ip", envOr("MESH_IP", ""));

    AssignmentConfig assign;
    assign.require_accept = false;   // 不握手：直接發 current_task，BT 的哨兵負責中斷（2026-10-12）
    assign.assign_hold = declare_parameter<double>("assign_hold", 0.4);   // spec §2.3 規則 1：2 個廣播週期
    assign.max_queued_fires = static_cast<std::size_t>(
      declare_parameter<int>("max_queued_fires", static_cast<int>(assign.max_queued_fires)));
    assign.max_queue_wait = declare_parameter<double>("max_queue_wait", assign.max_queue_wait);
    assign.overrun_margin = declare_parameter<double>("overrun_margin", assign.overrun_margin);
    // WAITING_SPEC（協定版本 4）：排第一但 TaskSpec 還沒收齊超過這麼久 → 向每個鄰居要、告警（task_spec_missing），不算失敗
    assign.spec_wait = declare_parameter<double>("spec_wait", assign.spec_wait);
    // all-or-nothing（CB-4 第二批）：湊齊後穩定多久才提交、等多久通知一次（task_orphaned GROUP_INCOMPLETE）
    assign.group_commit_hold = declare_parameter<double>("group_commit_hold", assign.group_commit_hold);
    assign.group_commit_timeout = declare_parameter<double>("group_commit_timeout", assign.group_commit_timeout);
    spec_wait_ = assign.spec_wait;
    clock_skew_warn_ = comm.clock_skew_warn;
    const int tick_ms = declare_parameter<int>("tick_ms", 10);

    state_ = s;
    comm_ = std::make_unique<CbbaComm>(s, scoring, comm);   // 每次啟動新的 session
    comm_->setParticipating(false, wallNow());   // 第一個 tick 依 participate 決定
    // 這台能做的動作（2026-11-20，使用者定）：由註冊表推導——actions.yaml 裡 open、有這個平台的實作、requires 的能力
    // 符合 fleet.yaml 宣告的（扣掉執行中故障的，E_HW → capability_restored）。TaskSpec 有不能做的動作就不出價
    //（unsupported_action）。沒有註冊表時不限制
    comm_->setActionLister(swarm_cbba::specActions);
    if (!gateway && registry) {
      action_registry_ = registry;
      const swarm_cbba::RobotEntry * me = registry->robot(static_cast<AgentId>(agent_id));
      platform_name_ = me != nullptr ? me->platform : (uav ? "uav" : "quadruped");
      updateSupportedActions(wallNow());
    }
    // 協同出價（09）：依賴的角色要等哪些里程碑，從 TaskSpec 的 wait_for 讀（和 teammates 的 gate 同一個解析）
    comm_->setWaitResolver([](const Task & task, const std::string & spec) {
        std::vector<WaitFor> waits;
        const auto gates = swarm_cbba::parseSpecGates(spec, task.ext.precedence, task.ext.role_index);
        for (const auto & g : gates.steps) {
          waits.insert(waits.end(), g.wait_for.begin(), g.wait_for.end());
        }
        return waits;
      });
    udp_ = std::make_unique<UdpLink>(udp);
    assignments_ = std::make_unique<AssignmentManager>(*comm_, assign,
        [this](int level, const std::string & text) {
          if (level >= 2) {
            RCLCPP_ERROR(get_logger(), "%s", text.c_str());
          } else if (level == 1) {
            RCLCPP_WARN(get_logger(), "%s", text.c_str());
          } else {
            RCLCPP_INFO(get_logger(), "%s", text.c_str());
          }
        });

    // ---------- 機內話題（QoS 和機器狗端的 task_manager 一致）----------
    current_pub_ = create_publisher<TaskMsg>(topic("current_task"), rclcpp::QoS(1).reliable().transient_local());
    // 晚啟動的 BT 也要知道之前結束的任務：transient_local、保留最近 100 個
    closed_pub_ = create_publisher<TaskMsg>(topic("task_closed"), rclcpp::QoS(100).reliable().transient_local());
    // 全隊已知的任務（無人機的火點去重複用，2026-10-14）：預設只有無人機發，狗的 cbba_node 完全不變
    // （publish_announced 參數，測試時狗也可以發）
    if (publish_announced) {
      announced_pub_ = create_publisher<TaskMsg>(topic("task_announced"),
          rclcpp::QoS(256).reliable().transient_local());
    }
    orphan_pub_ = create_publisher<TaskOrphanedMsg>(topic("task_orphaned"), rclcpp::QoS(20).reliable());
    // 排第一卻等 TaskSpec 超過 spec_wait（協定版本 4，2026-11-12）：每 spec_wait 發一次，給閘道重送、改版或取消
    spec_missing_pub_ = create_publisher<TaskMsg>(topic("task_spec_missing"), rclcpp::QoS(20).reliable());
    // 任務欄位補齊第二批（2026-11-18）：區域註冊表的告警（版本不同、不認得的政策）、能力恢復
    zone_warning_pub_ = create_publisher<std_msgs::msg::String>(topic("zone_warning"), rclcpp::QoS(20).reliable());
    capability_sub_ = create_subscription<std_msgs::msg::String>(topic("capability_restored"), rclcpp::QoS(10).reliable(),
        [this](std_msgs::msg::String::ConstSharedPtr msg) {onCapabilityRestored(*msg);});
    // 路徑（2026-10-27）：只要最新的一份，晚訂閱的也拿得到
    // 同機號衝突（協定版本 4，2026-11-11）：衝突的機號，每次新的衝突發一次（給閘道、地面站）
    conflict_pub_ = create_publisher<std_msgs::msg::UInt16>(topic("agent_conflict"), rclcpp::QoS(10).reliable());
    path_pub_ = create_publisher<std_msgs::msg::UInt64MultiArray>(topic("cbba_path"),
        rclcpp::QoS(1).reliable().transient_local());
    path_pub_->publish(std_msgs::msg::UInt64MultiArray());
    // 送出位元組的累計（2026-11-09，第 5 週頻寬圖）：[全部, 重傳, 轉送]，送進 UDP 之前（tc 丟掉的也算），
    // 每 tx_stats_sec 發一次；整合測試用固定的 10 s 區間相減，算每台的 TX、重傳 TX
    tx_stats_sec_ = declare_parameter<double>("tx_stats_sec", tx_stats_sec_);
    tx_pub_ = create_publisher<std_msgs::msg::UInt64MultiArray>(topic("cbba_tx"), rclcpp::QoS(10).reliable());
    // 分配結果（2-1b M0 第 4a 步）：預設只有閘道發
    if (declare_parameter<bool>("publish_assignments", gateway)) {
      assignments_period_ = declare_parameter<double>("assignments_period", assignments_period_);
      assignments_pub_ = create_publisher<AssignmentsMsg>(topic("assignments"),
          rclcpp::QoS(1).reliable().transient_local());
    }
    // 各載具的位置與新鮮度（2026-11-25，事件狀態確認）：預設只有閘道發
    if (declare_parameter<bool>("publish_agent_presence", gateway)) {
      presence_period_ = declare_parameter<double>("agent_presence_period", presence_period_);
      presence_pub_ = create_publisher<PresencesMsg>(topic("agent_presence"), rclcpp::QoS(5).reliable());
    }
    if (gateway) {
      // 連鎖撤銷（CB-4 第三批）：暫時不完整（沒有能做的載具、沒人得標、執行者失聯）等多久
      GatewayConfig gc;
      gc.group_recovery_timeout = declare_parameter<double>("group_recovery_timeout_s", gc.group_recovery_timeout);
      // 對照表存檔（任務欄位補齊 01，2026-11-17）：(incident_id, role) → task_id，閘道重開後沿用；空字串 = 不存
      gc.restore_confirm = declare_parameter<double>("restore_confirm_s", gc.restore_confirm);
      // 單獨 P0 任務沒人得標的看門狗（任務欄位補齊 07）：0 = 不用
      gc.p0_unassigned_timeout = declare_parameter<double>("p0_unassigned_timeout_s", gc.p0_unassigned_timeout);
      // O3 時已有正式指派的 optional 角色，等執行者自己做完多久才略過（2026-11-28）
      gc.optional_finish_grace = declare_parameter<double>("optional_finish_grace_s", gc.optional_finish_grace);
      gateway_ = std::make_unique<Gateway>(*comm_, gc);
      gateway_state_file_ = declare_parameter<std::string>("gateway_state_file",
          state_dir + "/gateway_" + std::to_string(agent_id) + ".state");
      registry_ = registry;   // event_type、task_type、role 的名稱 → 編號
      if (!registry_) {
        RCLCPP_WARN(get_logger(), "閘道沒有註冊表（registry_dir）：注入的 event_type、task_type、role 照收，編號都是 0（UNKNOWN）");
      }
      loadGatewayState(wallNow());
      // 核准（任務欄位補齊 12，2026-11-18）：none（都不用核准，測試用）／risk（規劃器要求、事件類型 requires_approval、
      // 風險 high 的動作；預設）／strict（再加實作還沒 field_verified 的動作）。稽核紀錄一行一筆附加在 approvals_log
      approval_policy_ = declare_parameter<std::string>("approval_policy", "risk");
      // 平台還沒實作的動作只警告（2026-11-19）：動作合法就照收，各台由註冊表推導能做的動作決定能不能出價；
      // 不認得的動作、參數、location 等照樣拒絕
      spec_options_.platform_support_is_error = false;
      if (approval_policy_ != "none" && approval_policy_ != "risk" && approval_policy_ != "strict") {
        throw std::invalid_argument("approval_policy must be none, risk or strict");
      }
      approvals_log_ = declare_parameter<std::string>("approvals_log",
          state_dir + "/gateway_" + std::to_string(agent_id) + "_approvals.log");
      approvals_pub_ = create_publisher<ApprovalStateMsg>(topic("approvals"), rclcpp::QoS(50).reliable().transient_local());
      // 結果與證據（任務欄位補齊 11、03，2026-11-18）：GCS／VMS 從話題拿，另外附加在 state_dir 的紀錄檔
      reports_pub_ = create_publisher<TaskReportMsg>(topic("task_reports"), rclcpp::QoS(100).reliable().transient_local());
      evidence_pub_ = create_publisher<IncidentEvidenceMsg>(topic("incident_evidence"),
          rclcpp::QoS(100).reliable().transient_local());
      reports_log_ = declare_parameter<std::string>("reports_log",
          state_dir + "/gateway_" + std::to_string(agent_id) + "_reports.log");
      evidence_log_ = declare_parameter<std::string>("evidence_log",
          state_dir + "/gateway_" + std::to_string(agent_id) + "_evidence.log");
      approve_srv_ = create_service<ApproveTaskSrv>(topic("approve_task"),
          [this](const std::shared_ptr<ApproveTaskSrv::Request> req,
          std::shared_ptr<ApproveTaskSrv::Response> res) {onApprove(*req, *res);});
      if (!registry_) {
        RCLCPP_WARN(get_logger(), "閘道沒有註冊表：TaskSpec 不檢查（動作、參數、位置），核准只看 requires_approval");
      }
      incident_states_pub_ = create_publisher<IncidentStateMsg>(topic("incident_updates"), rclcpp::QoS(50).reliable());
      fallback_pub_ = create_publisher<FallbackRequestMsg>(topic("fallback_request"),
          rclcpp::QoS(20).reliable().transient_local());
      inject_srv_ = create_service<InjectTaskSrv>(topic("inject_task"),
          [this](const std::shared_ptr<InjectTaskSrv::Request> req,
          std::shared_ptr<InjectTaskSrv::Response> res) {onInject(*req, *res);});
      // 能力的故障與恢復（2026-12-12）：E_HW 回報的故障能力是「故障」狀態，不是拿掉。值班從這裡看誰的哪個工具壞了
      // （capability_faults：fleet.yaml 宣告的扣掉 AGENT_STATE 的可用能力），修好後下達恢復（restore_capability）
      restore_topic_ = topic("restore_capability");
      restore_srv_ = create_service<RestoreCapabilitySrv>(restore_topic_,
          [this](const std::shared_ptr<RestoreCapabilitySrv::Request> req,
          std::shared_ptr<RestoreCapabilitySrv::Response> res) {onRestoreCapability(*req, *res);});
      faults_pub_ = create_publisher<std_msgs::msg::String>(topic("capability_faults"),
          rclcpp::QoS(1).reliable().transient_local());
      if (epoch_ == 0) {
        RCLCPP_WARN(get_logger(), "閘道沒有世代：inject_task 會全部拒絕");
      }
    }
    if (participate_ == "state") {
      // best effort 的訂閱可以接 reliable 和 best effort 的發布（BT 用 reliable）
      state_sub_ = create_subscription<RobotStateMsg>(
        topic("robot_state"), rclcpp::QoS(10).best_effort(),
        [this](RobotStateMsg::ConstSharedPtr msg) {onRobotState(*msg);});
    }
    // 任務結果、新任務只有一則，掉了就沒有了：用 reliable（發的一方也要用 reliable）
    result_sub_ = create_subscription<TaskResultMsg>(
      topic("task_result"), rclcpp::QoS(20).reliable(),
      [this](TaskResultMsg::ConstSharedPtr msg) {onTaskResult(*msg);});
    // new_task 可能一次來很多（整區巡檢點）：佇列要夠深，否則 callback 來不及處理時舊的會被蓋掉
    new_task_sub_ = create_subscription<TaskMsg>(
      topic("new_task"), rclcpp::QoS(256).reliable(),
      [this](TaskMsg::ConstSharedPtr msg) {onNewTask(*msg);});
    cancel_sub_ = create_subscription<TaskMsg>(
      topic("cancel_task"), rclcpp::QoS(20).reliable(),
      [this](TaskMsg::ConstSharedPtr msg) {onCancelTask(*msg);});
    // 偵測（2026-11-14）：偵測器一次可能來很多，佇列深一點；閘道也收（本機的固定攝影機等）
    detection_sub_ = create_subscription<DetectionMsg>(
      topic("detection"), rclcpp::QoS(100).reliable(),
      [this](DetectionMsg::ConstSharedPtr msg) {onDetection(*msg);});
    if (gateway) {
      detections_pub_ = create_publisher<DetectionMsg>(topic("detections"), rclcpp::QoS(100).reliable());
    }
    // 角色協同（CB-4 第一批，2026-11-16）：BT 回報進度、CBBA 發同組角色的狀況與這個角色每一步的 gate
    progress_sub_ = create_subscription<TaskProgressMsg>(
      topic("task_progress"), rclcpp::QoS(10).reliable(),
      [this](TaskProgressMsg::ConstSharedPtr msg) {onTaskProgress(*msg);});
    teammates_pub_ = create_publisher<TeammatesMsg>(topic("teammates"), rclcpp::QoS(1).reliable().transient_local());
    // 執行中的角色回報 incident 的位置與追蹤更新（第三批）：送 Proposal 給組的閘道
    incident_sub_ = create_subscription<IncidentUpdateMsg>(
      topic("incident_update"), rclcpp::QoS(10).reliable(),
      [this](IncidentUpdateMsg::ConstSharedPtr msg) {onIncidentUpdate(*msg);});

    timer_ = create_wall_timer(std::chrono::milliseconds(tick_ms), [this]() {step();});

    RCLCPP_INFO(get_logger(),
      "agent %d（%s）：UDP %s:%u（網卡 %s），session %016llX；話題 %s %s %s %s；參與出價：%s",
      agent_id, agent_type.c_str(), udp.group.c_str(), udp.port,
      udp.interface_ip.empty() ? "系統預設" : udp.interface_ip.c_str(),
      static_cast<unsigned long long>(comm_->sessionId()), current_pub_->get_topic_name(),
      state_sub_ ? state_sub_->get_topic_name() : "（不訂閱 robot_state）",
      result_sub_->get_topic_name(), new_task_sub_->get_topic_name(),
      participate_ == "always" ? "一律（位置與電量來自參數）" :
      participate_ == "never" ? "永不（閘道：提供 inject_task）" :
      "robot_state 在 state_timeout 內有更新且 mode = AUTO");
    if (gateway) {
      RCLCPP_INFO(get_logger(), "閘道：非競標的 CBBA 協定節點（建立、同步、監控、關閉任務），不屬於任何載具平台、"
        "不列入能力統計（agent_type、capabilities 參數不用）");
    } else {
      RCLCPP_INFO(get_logger(), "平台 %s，能力 %s%s", platformName(platformOf(s.type)),
        capabilitiesToString(availableCaps(s)).c_str(), s.capabilities == 0 ? "（依 agent_type 的預設）" : "");
    }
  }

  ~CbbaNode() override
  {
    if (lock_fd_ >= 0) {
      ::close(lock_fd_);   // 釋放程序鎖（程序結束時核心也會釋放）
    }
  }

private:
  // 讀世代、+ 1、寫回（先寫暫存檔再 rename，寫到一半斷電也不會留下壞掉的檔案）。寫回成功才用：
  // 寫不回去的話下次啟動會拿到同一個世代，建立的 task_id 會和這次的撞在一起。
  // 讀寫失敗時：required（閘道）拒絕啟動；否則（機器人，很少建任務）用隨機世代並警告
  Epoch loadEpoch(const std::string & dir, int agent_id, bool required)
  {
    const std::string path = dir + "/epoch_" + std::to_string(agent_id);
    std::string error;
    unsigned long previous = 0;
    {
      std::ifstream in(path);
      if (in && !(in >> previous)) {
        error = "內容不是數字";
      }
    }
    if (error.empty() && previous > 0xFFFFu) {
      error = "內容超過 65535";
    }
    Epoch epoch = 0;
    if (error.empty()) {
      epoch = nextEpoch(static_cast<Epoch>(previous));
      std::error_code ec;
      std::filesystem::create_directories(dir, ec);
      const std::string tmp = path + ".tmp";
      {
        std::ofstream out(tmp, std::ios::trunc);
        out << epoch << "\n";
        out.flush();
        if (!out) {
          error = "寫不進 " + tmp;
        }
      }
      if (error.empty()) {
        std::filesystem::rename(tmp, path, ec);
        if (ec) {
          error = "rename 失敗：" + ec.message();
        }
      }
    }
    if (error.empty()) {
      RCLCPP_INFO(get_logger(), "世代 %u（%s，上次 %lu）", static_cast<unsigned>(epoch), path.c_str(), previous);
      return epoch;
    }
    if (required) {
      throw std::runtime_error("epoch file " + path + ": " + error + "（epoch_required = true，拒絕啟動）");
    }
    std::random_device rd;
    epoch = static_cast<Epoch>(1 + rd() % 0xFFFFu);
    RCLCPP_WARN(get_logger(), "世代檔 %s：%s → 改用隨機世代 %u（重開機後可能和之前的撞，機器人很少建任務所以只警告）",
      path.c_str(), error.c_str(), static_cast<unsigned>(epoch));
    return epoch;
  }

  // 金鑰檔：一行「機號 key_id 十六進位金鑰」（≥ 16 B），# 開頭與空行略過
  static std::vector<SecurityConfig::Key> loadSecurityKeys(const std::string & path)
  {
    if (path.empty()) {
      throw std::runtime_error("security_mode is not off but security_keys_file is empty");
    }
    std::ifstream in(path);
    if (!in) {
      throw std::runtime_error("cannot read security_keys_file " + path);
    }
    std::vector<SecurityConfig::Key> keys;
    std::string line;
    int n = 0;
    while (std::getline(in, line)) {
      ++n;
      const auto first = line.find_first_not_of(" \t");
      if (first == std::string::npos || line[first] == '#') {
        continue;
      }
      std::istringstream ls(line);
      long agent = 0;
      long key_id = 0;
      std::string hex;
      if (!(ls >> agent >> key_id >> hex) || agent < 1 || agent > 65534 || key_id < 1 || key_id > 65535 ||
        hex.size() % 2 != 0 || hex.size() < 32 || hex.find_first_not_of("0123456789abcdefABCDEF") != std::string::npos)
      {
        throw std::runtime_error("security_keys_file " + path + " line " + std::to_string(n) +
                ": want \"agent key_id hex(>=16 bytes)\"");
      }
      SecurityConfig::Key k;
      k.agent = static_cast<AgentId>(agent);
      k.key_id = static_cast<std::uint16_t>(key_id);
      for (std::size_t i = 0; i < hex.size(); i += 2) {
        k.secret.push_back(static_cast<std::uint8_t>(std::stoi(hex.substr(i, 2), nullptr, 16)));
      }
      keys.push_back(std::move(k));
    }
    return keys;
  }

  // 簽章被擋下的（驗不過、未授權的 issuer、沒簽章、同一個 nonce 不同內容）：第一次馬上警告，之後最多每 10 s 彙總一次
  //（被擋的任務會一直重播、被轉送，每一則都算，不限速會洗版）
  void reportSecurity(double now)
  {
    const CommStats & st = comm_->stats();
    const std::array<int, 4> now_counts{st.bad_signatures, st.unauthorized_issuers, st.unsigned_rejected,
      st.signature_conflicts};
    if (now_counts != security_counts_ && (security_last_ < 0.0 || now - security_last_ >= 10.0)) {
      security_last_ = now;
      RCLCPP_WARN(get_logger(), "簽章：丟掉的封包累計 驗不過 %d、未授權的 issuer %d、沒簽章 %d、同 nonce 不同內容 %d（驗過 %d、重複 %d）",
        st.bad_signatures, st.unauthorized_issuers, st.unsigned_rejected, st.signature_conflicts, st.signature_ok,
        st.signed_repeats);
      security_counts_ = now_counts;
    }
  }

  // 同一機號只能有一個 cbba_node。檔案裡寫 PID 方便查是誰拿著
  void acquireLock(const std::string & dir, int agent_id)
  {
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    const std::string path = dir + "/agent" + std::to_string(agent_id) + ".lock";
    lock_fd_ = ::open(path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0666);
    if (lock_fd_ < 0) {
      throw std::runtime_error("cannot open lock file " + path + ": " + std::strerror(errno));
    }
    if (::flock(lock_fd_, LOCK_EX | LOCK_NB) != 0) {
      char holder[32] = {0};
      const ssize_t n = ::pread(lock_fd_, holder, sizeof(holder) - 1, 0);
      ::close(lock_fd_);
      lock_fd_ = -1;
      std::string pid = n > 0 ? std::string(holder, static_cast<std::size_t>(n)) : std::string("?");
      pid.erase(pid.find_last_not_of("\n ") + 1);
      throw std::runtime_error("agent " + std::to_string(agent_id) +
              " already has a running cbba_node (lock " + path + ", pid " + pid + ")");
    }
    const std::string pid = std::to_string(::getpid()) + "\n";
    if (::ftruncate(lock_fd_, 0) != 0 || ::pwrite(lock_fd_, pid.data(), pid.size(), 0) < 0) {
      RCLCPP_WARN(get_logger(), "程序鎖 %s：寫入 PID 失敗（鎖照樣有效）", path.c_str());
    }
    RCLCPP_INFO(get_logger(), "程序鎖 %s", path.c_str());
  }

  // ===========================================================================
  // 機內輸入
  // ===========================================================================
  void onRobotState(const RobotStateMsg & msg)
  {
    if (msg.agent_id != agent_id_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "robot_state 的 agent_id 是 %u，不是 %u：略過", msg.agent_id, agent_id_);
      return;
    }
    state_.position = {msg.position.x, msg.position.y, msg.position.z};
    if (msg.battery >= 0.0f) {   // 負值 = 不知道，沿用上一筆
      state_.battery = msg.battery;
    }
    if (!have_state_) {
      if (!home_fixed_) {
        state_.home = state_.position;   // 第一次收到的位置當返航點（沒給 home_position 時）
      }
      RCLCPP_INFO(get_logger(), "返航點 map (%.1f, %.1f, %.1f)，電量 %.0f%%",
        state_.home.x, state_.home.y, state_.home.z, state_.battery);
    }
    if (have_state_ && msg.mode != mode_) {
      // 格式照機器狗端（伯宇的 e2e 腳本 grep「mode 0 → 1」），名稱補在後面
      RCLCPP_INFO(get_logger(), "mode %u → %u（%s → %s）", mode_, msg.mode, modeName(mode_),
        modeName(msg.mode));
    }
    mode_ = msg.mode;
    have_state_ = true;
    last_state_ = wallNow();
  }

  void onNewTask(const TaskMsg & msg)
  {
    const double now = wallNow();
    // 協定版本 3 的 TASK_ANNOUNCE 只帶舊型任務（1～3）；新型任務（type 0，平台／能力／優先級）是協定版本 4、由閘道建立
    if (msg.type < TaskMsg::AIR_RECON || msg.type > TaskMsg::PATROL) {
      RCLCPP_WARN(get_logger(), "新任務 %s 沒有加入：type %u 不是 1～3", taskName(msg.task_id).c_str(), msg.type);
      return;
    }
    Task t;
    t.id = msg.task_id;
    t.type = static_cast<TaskType>(msg.type);
    t.position = {msg.position.x, msg.position.y, msg.position.z};
    // BT 常給地面的座標（z = 0）。低於巡檢高度時改成巡檢高度，否則每段距離都多算到地面的高度差，
    // 耗電也估錯。要和執行者（BT 的巡檢高度）一致。地面處置任務不改
    if (t.type == TaskType::AIR_RECON && t.position.z < recon_altitude_) {
      t.position.z = recon_altitude_;
    }
    t.created = msg.created.sec == 0 && msg.created.nanosec == 0 ? now : fromRosTime(msg.created);
    // 沒給期限：出價用預設 300 s；排隊的最大等待（max_queue_wait）從 created 算，不會每輪重新起算
    t.explicit_deadline = msg.deadline_sec > 0.0f;
    t.deadline_sec = t.explicit_deadline ? msg.deadline_sec : 300.0;
    t.value = msg.value;
    t.duration_sec = msg.duration_sec;
    t.status_stamp = t.created;
    // TaskSpec（協定版本 4）：new_task 帶 spec 的話一起送給全隊（閘道注入在第 4 步；這裡給測試、整合用）
    if (comm_->addLocalTask(t, now, msg.spec)) {
      RCLCPP_INFO(get_logger(), "新任務 %s (%.1f, %.1f, %.1f) value %.0f，期限 %.0f s%s",
        taskName(t.id).c_str(), t.position.x, t.position.y, t.position.z, t.value, t.deadline_sec,
        msg.spec.empty() ? "" : ("，TaskSpec " + std::to_string(msg.spec.size()) + " B").c_str());
    } else {
      RCLCPP_WARN(get_logger(),
        "新任務 %s 沒有加入：task_id 要是 %u × 65536 + 流水號，而且不能和已知的任務重複",
        taskName(msg.task_id).c_str(), comm_->id());
    }
  }

  // 只接受目前 current_task 上的任務的回報；指派版本由節點自己補（BT 不用帶）
  void onTaskResult(const TaskResultMsg & msg)
  {
    const std::string name = taskName(msg.task_id);
    const double now = wallNow();
    // 格式照機器狗端（e2e 腳本 grep「reason 2，detail「…」」），reason 的名稱只能補在最後
    RCLCPP_INFO(get_logger(), "task_result %s：success %d，reason %u，detail「%s」（%s）",
      name.c_str(), msg.success ? 1 : 0, msg.reason, msg.detail.c_str(), reasonName(msg.reason));
    if (!msg.failure_code.empty() || !msg.findings_uri.empty()) {
      RCLCPP_INFO(get_logger(), "task_result %s：failure_code「%s」，failed_capability「%s」，findings_uri「%s」",
        name.c_str(), msg.failure_code.c_str(), msg.failed_capability.c_str(), msg.findings_uri.c_str());
    }
    const auto & active = assignments_->active();
    if (!active || active->task != msg.task_id) {
      RCLCPP_WARN(get_logger(), "任務 %s 的回報拒絕：不是目前 current_task 上的任務（目前是 %s），任務狀態不變",
        name.c_str(), active ? taskName(active->task).c_str() : "無");
      return;
    }
    // 介面 v2.0：有 failure_code 時依合約第三節的表決定 reason（BT 填的 reason 不看）；空的或不認得的照舊用 reason
    std::uint8_t reason = msg.reason;
    std::optional<FailureCodeInfo> code;
    if (!msg.success && !msg.failure_code.empty()) {
      code = failureCodeInfo(msg.failure_code);
      if (code) {
        reason = static_cast<std::uint8_t>(code->cls);
        if (reason != msg.reason) {
          RCLCPP_INFO(get_logger(), "任務 %s：failure_code %s → reason %s（BT 填的 reason %u 不看）", name.c_str(),
            msg.failure_code.c_str(), reasonName(reason), msg.reason);
        }
      } else {
        RCLCPP_WARN(get_logger(), "任務 %s：不認得的 failure_code「%s」，照 reason %u（%s）", name.c_str(),
          msg.failure_code.c_str(), msg.reason, reasonName(msg.reason));
      }
    }
    // spec §2.3 規則 3：PERMANENT 這台永久不再對它出價，PREEMPTED preempt_exclude_sec 秒，
    // 其他（TRANSIENT／STOPPED）failure_exclude_sec 秒
    const double exclude = reason == TaskResultMsg::PERMANENT ? kInf :
      reason == TaskResultMsg::PREEMPTED ? preempt_exclude_sec_ : failure_exclude_sec_;
    const std::uint64_t held_version = active->version;   // onResult 之後 active 會清掉
    const ReleaseReason release = releaseReasonOf(msg, reason);
    const ReportCheck check = assignments_->onResult(msg.task_id, held_version, msg.success, now, exclude, release);
    if (check != ReportCheck::ACCEPTED) {
      RCLCPP_WARN(get_logger(), "任務 %s 的回報拒絕（%s），任務狀態不變", name.c_str(), toString(check));
      return;
    }
    sendReport(msg, held_version, now);
    // 括號內照機器狗端放 detail（比 reason 名稱具體）；BT 沒給 detail 時用失敗碼，再沒有用 reason 名稱
    const char * why = !msg.detail.empty() ? msg.detail.c_str() :
      !msg.failure_code.empty() ? msg.failure_code.c_str() : reasonName(reason);
    if (msg.success) {
      reported_at_[msg.task_id] = now;
      RCLCPP_INFO(get_logger(), "任務 %s 完成，等待全隊確認", name.c_str());
    } else if (std::isinf(exclude)) {
      RCLCPP_WARN(get_logger(), "任務 %s 失敗（%s），交回競標池，這台不再接", name.c_str(), why);
    } else {
      RCLCPP_WARN(get_logger(), "任務 %s 失敗（%s），交回競標池，這台 %.0f s 內不接",
        name.c_str(), why, exclude);
    }
    // TRANSIENT 才算「這台做這個點會失敗」：之後的出價打折，別台優先接手（上面的 log 格式照機器狗端，另外印一行）
    if (!msg.success && code) {
      applyFailureCode(msg, *code);
    }
    if (!msg.success && reason == TaskResultMsg::TRANSIENT) {
      comm_->countFailure(msg.task_id, now);
      const auto & agent = comm_->agent();
      const int f = agent.failures(msg.task_id);
      const auto it = agent.tasks().find(msg.task_id);
      const double p = it == agent.tasks().end() ? 1.0 : it->second.success_prob;
      const int max_failures = agent.params().max_failures;
      if (max_failures > 0 && f >= max_failures) {
        RCLCPP_WARN(get_logger(), "任務 %s 這台失敗 %d 次（max_failures %d），之後不再接", name.c_str(), f, max_failures);
      } else {
        RCLCPP_INFO(get_logger(), "任務 %s 這台失敗 %d 次，估計成功率 %.2f，之後的出價打折", name.c_str(), f, p);
      }
    }
  }

  // 失敗碼的附帶處理（合約第三節的表「另外」那一欄）：E_HW 拿掉故障的能力（下一個 tick 經 setState 生效、AGENT_STATE
  // 廣播的可用能力跟著少，閘道的機隊可行性、O1 看得到）；E_PRECONDITION 發 task_orphaned 給值班。
  // 拿掉的能力等 capability_restored（能力名稱）放回來，或 cbba_node 重開（2026-11-18）
  void applyFailureCode(const TaskResultMsg & msg, const FailureCodeInfo & code)
  {
    const std::string name = taskName(msg.task_id);
    if (code.drop_capability) {
      const auto cap = capabilityFromName(msg.failed_capability);
      if (!cap) {
        RCLCPP_WARN(get_logger(), "任務 %s：%s 沒帶認得的 failed_capability（「%s」），能力不變", name.c_str(),
          msg.failure_code.c_str(), msg.failed_capability.c_str());
      } else if ((state_.failed_caps & capBit(*cap)) == 0) {
        state_.failed_caps |= capBit(*cap);
        RCLCPP_WARN(get_logger(), "能力 %s 故障（任務 %s 回報 %s）：之後不對需要它的任務出價，到 capability_restored 或重開為止；"
          "可用能力 %s", capabilityName(*cap), name.c_str(), msg.failure_code.c_str(),
          capabilitiesToString(availableCaps(state_)).c_str());
        updateSupportedActions(wallNow());   // 需要這個能力的動作暫時不能做
      }
    }
    if (code.notify_orphan) {
      const auto it = comm_->agent().tasks().find(msg.task_id);
      if (it != comm_->agent().tasks().end()) {
        publishOrphan(it->second, TaskOrphanedMsg::PRECONDITION, 0.0,
          "執行端回報 " + msg.failure_code + (msg.detail.empty() ? "" : "：" + msg.detail));
      }
    }
  }

  void publishOrphan(const Task & task, std::uint8_t reason, double waited, const std::string & detail)
  {
    TaskOrphanedMsg m;
    m.task = toMsg(task);
    m.reason = reason;
    m.waited_sec = static_cast<float>(waited);
    m.detail = detail;
    orphan_pub_->publish(m);
    RCLCPP_INFO(get_logger(), "task_orphaned %s：%s（%s）", taskName(task.id).c_str(), orphanReasonName(reason),
      detail.c_str());
  }

  // 孤兒任務：開著、沒有人得標、也沒有正式指派，超過 orphan_warn_sec 印警告、發 task_orphaned 一次；之後有人得標時印一行。
  // 每台各自看本機的表（得標者經由 CBBA_STATE 傳到每台），不需要知道別台的排除狀態
  void checkOrphans(double now)
  {
    if (!(orphan_warn_sec_ > 0.0) && !(orphan_no_capable_sec_ > 0.0)) {
      return;
    }
    const auto & agent = comm_->agent();
    for (const auto & [id, task] : agent.tasks()) {
      const AgentId winner = agent.winner(id);
      const AgentId assignee = comm_->assignment(id).assignee;
      // 過期的任務（2026-11-13）：沒人出價是正常的，等建立者關掉，不算孤兒
      if (task.status != TaskStatus::OPEN || winner != kNoAgent || assignee != kNoAgent ||
        comm_->expired(id, now))
      {
        if (orphan_warned_.erase(id) > 0 && task.status == TaskStatus::OPEN &&
          (winner != kNoAgent || assignee != kNoAgent))
        {
          RCLCPP_INFO(get_logger(), "任務 %s 有人得標了（agent %u），不再是孤兒任務", taskName(id).c_str(),
            winner != kNoAgent ? winner : assignee);
        }
        unassigned_since_.erase(id);
        no_capable_since_.erase(id);
        continue;
      }
      const double since = unassigned_since_.emplace(id, now).first->second;
      // 全隊沒有能做的載具（介面 v2.0）：能力問題，等多久都不會有人接，持續 orphan_no_capable_sec 就報（每個任務一次）
      if (orphan_no_capable_sec_ > 0.0 && comm_->capableAgents(task, now).empty()) {
        const double nc_since = no_capable_since_.emplace(id, now).first->second;
        if (now - nc_since >= orphan_no_capable_sec_ && no_capable_warned_.insert(id).second) {
          const std::string need = std::string("平台 ") + platformName(effectivePlatform(task)) + "、能力 " +
            capabilitiesToString(effectiveRequiredCaps(task));
          RCLCPP_WARN(get_logger(), "孤兒任務 %s：全隊（聽得到的載具）沒有一台符合（%s），請地面站處理",
            taskName(id).c_str(), need.c_str());
          publishOrphan(task, TaskOrphanedMsg::NO_CAPABLE, now - nc_since, "全隊沒有載具符合：" + need);
        }
      } else {
        no_capable_since_.erase(id);
      }
      // 全隊沒有能做的載具時不報 NO_WINNER（已經報過 NO_CAPABLE，原因不同、不重複）
      if (orphan_warn_sec_ > 0.0 && now - since >= orphan_warn_sec_ && no_capable_since_.count(id) == 0 &&
        orphan_warned_.insert(id).second)
      {
        RCLCPP_WARN(get_logger(), "孤兒任務 %s (%.1f, %.1f, %.1f)：開著但 %.0f s 沒有人得標"
          "（能做的載具可能都被永久排除、不在 AUTO 或失聯），請地面站處理", taskName(id).c_str(),
          task.position.x, task.position.y, task.position.z, now - since);
        publishOrphan(task, TaskOrphanedMsg::NO_WINNER, now - since,
          "開著但 " + std::to_string(static_cast<int>(now - since)) + " s 沒有人得標");
      }
    }
  }

  void onCancelTask(const TaskMsg & msg)
  {
    const ReportCheck check = comm_->cancelTask(msg.task_id, wallNow());
    if (check == ReportCheck::ACCEPTED) {
      RCLCPP_INFO(get_logger(), "取消任務 %s，通知全隊", taskName(msg.task_id).c_str());
    } else {
      RCLCPP_WARN(get_logger(), "取消任務 %s 拒絕：%s", taskName(msg.task_id).c_str(), toString(check));
    }
  }

  // robot_state → 參與出價（spec §2.3 規則 2、4）。AGENT_STATE 的飛行狀態旗標不再有來源，送 false
  void updateStatus(double now)
  {
    VehicleStatus status;
    bool participate = true;
    if (participate_ == "state") {
      const bool fresh = have_state_ && now - last_state_ <= state_timeout_;
      status.telemetry_ok = fresh;
      participate = fresh && mode_ == RobotStateMsg::AUTO;
      // 之後原因不明的結束（停止參與 → 任務不在路徑上）用這個原因（2026-11-25，TASK_RELEASE）
      comm_->setReleaseHint(!fresh ? ReleaseReason::UNKNOWN : mode_ == RobotStateMsg::MANUAL ?
        ReleaseReason::MANUAL_TAKEOVER : mode_ == RobotStateMsg::ESTOP ? ReleaseReason::EMERGENCY_STOP :
        ReleaseReason::UNKNOWN);
    } else {
      status.telemetry_ok = true;
      participate = participate_ == "always";
    }
    comm_->setStatus(status);
    if (participate != comm_->participating()) {
      comm_->setParticipating(participate, now);
      RCLCPP_INFO(get_logger(), participate ? "開始參與出價" : "停止參與出價，釋放手上的任務");
    }
  }

  // ===========================================================================
  // 每個 tick：收 UDP → 協定層 → 送 UDP → 指派流程 → current_task
  // ===========================================================================
  void step()
  {
    const double now = wallNow();
    updateStatus(now);
    comm_->setState(state_);

    for (const auto & bytes : udp_->receiveAll()) {
      comm_->receive(bytes, now);
    }
    for (const auto & bytes : comm_->poll(now)) {
      if (!udp_->send(bytes)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "UDP 送出失敗");
      }
    }

    assignments_->setExec(ExecInput{}, now);   // 不握手、沒有 BT 的執行狀態
    assignments_->step(now);
    assignments_->takeRequests();              // 不握手：沒有要送給 BT 的請求
    // all-or-nothing 的組等太久（CB-4 第二批）：通知一次，繼續等
    for (const GroupTimeout & g : assignments_->takeGroupTimeouts()) {
      const auto it = comm_->agent().tasks().find(g.task);
      if (it == comm_->agent().tasks().end()) {
        continue;
      }
      std::string missing;
      for (const std::uint8_t r : g.missing) {
        missing += (missing.empty() ? "" : "、") + std::to_string(r);
      }
      publishOrphan(it->second, TaskOrphanedMsg::GROUP_INCOMPLETE, g.waited,
        "all-or-nothing 的組還缺 role " + missing + "，繼續等（不建立正式指派）");
    }
    publishOutputs(now);
    publishAssignments(now);
    publishPresence(now);
    dropOptionals(now);
    handleWatchdog(now);
    handleTimeouts();
    reportSecurity(now);
    if (gateway_) {
      publishApprovals(now);
      handleReports(now);
    }
    handleZoneWarnings();
    handleClockSkew();
    saveGatewayState();
    handleIncidents(now);
    handleGroupFailures(now);
    checkSpecWait(now);
    handleDetections(now);
    publishTeammates(now);
    report(now);
    logStats(now);
    publishTx(now);
  }

  // platforms.yaml 的成本模型（M1 1d，2026-11-15）：優先順序 程式預設 < 註冊表 < 明確給的參數（命令列、params 檔，
  // 測試、SITL 用）；明確給的和註冊表不同時印警告。endurance_s > 0 的平台每公尺、每秒耗電由續航換算
  void applyPlatform(const swarm_cbba::PlatformEntry & p, AgentState & s)
  {
    const auto & given = get_node_parameters_interface()->get_parameter_overrides();
    const auto pick = [&](const char * name, double & field, double value) {
        if (given.count(name) == 0) {
          field = value;
        } else if (std::fabs(field - value) > 1e-9) {
          RCLCPP_WARN(get_logger(), "註冊表：%s 用參數的 %.4g（platforms.yaml 的 %s 是 %.4g）", name, field,
            p.name.c_str(), value);
        }
      };
    pick("cruise_speed", s.cruise_speed, p.cruise_speed);
    pick("safety_reserve", s.safety_reserve, p.safety_reserve);
    // 做完要不要回返航點（2026-12-11）：原本讀進來沒用，耗電一律算回程；參數 must_return 優先
    s.must_return = given.count("must_return") > 0 ? get_parameter("must_return").as_bool() : p.must_return;
    const bool explicit_energy = given.count("energy_per_meter") > 0 || given.count("hover_energy_per_sec") > 0;
    double endurance = p.endurance_s;
    if (given.count("endurance_s") > 0) {
      endurance = get_parameter("endurance_s").as_double();
    }
    if (endurance > 0.0 && !explicit_energy) {
      const EnduranceEnergy e = energyFromEndurance(endurance, s.cruise_speed);
      s.hover_energy_per_sec = e.hover_energy_per_sec;
      s.energy_per_meter = e.energy_per_meter;
    } else {
      pick("energy_per_meter", s.energy_per_meter, p.energy_per_meter);
      pick("hover_energy_per_sec", s.hover_energy_per_sec, p.hover_energy_per_sec);
    }
    RCLCPP_INFO(get_logger(), "註冊表的平台 %s：速度 %.2f m/s、每公尺 %.4f %%、每秒 %.4f %%%s、存量 %.0f %%、bundle 上限 %zu、%s",
      p.name.c_str(), s.cruise_speed, s.energy_per_meter, s.hover_energy_per_sec,
      endurance > 0.0 && !explicit_energy ? "（續航換算）" : "", s.safety_reserve, p.max_bundle,
      s.must_return ? "耗電算回程" : "不用回返航點");
  }

  // ===========================================================================
  // 角色協同（CB-4 第一批，2026-11-16，cbba_core/doc/cb4_design.md）
  // ===========================================================================
  // BT 的進度：要是目前 current_task 上的任務；轉成 TASK_PROGRESS 送全隊。phase BLOCKED（停在 wait_for）時
  // 保持正式指派，停住的時間不計入執行逾時
  void onTaskProgress(const TaskProgressMsg & msg)
  {
    const double now = wallNow();
    const std::string name = taskName(msg.task_id);
    const auto & active = assignments_->active();
    if (!active || active->task != msg.task_id) {
      RCLCPP_WARN(get_logger(), "task_progress %s 忽略：不是目前 current_task 上的任務（目前是 %s）", name.c_str(),
        active ? taskName(active->task).c_str() : "無");
      return;
    }
    if (msg.phase > kMaxPhase) {
      RCLCPP_WARN(get_logger(), "task_progress %s 忽略：phase %u 超出範圍", name.c_str(), msg.phase);
      return;
    }
    std::vector<std::string> unknown;
    MilestoneMask reached = parseMilestones(msg.milestones, &unknown);
    for (const std::string & u : unknown) {
      RCLCPP_WARN(get_logger(), "task_progress %s：不認得的里程碑「%s」，忽略", name.c_str(), u.c_str());
    }
    const MilestoneMask by_node = milestoneBit(Milestone::ACCEPTED) | milestoneBit(Milestone::COMPLETED);
    if ((reached & by_node) != 0) {
      RCLCPP_WARN(get_logger(), "task_progress %s：accepted、completed 由 cbba_node 判定，BT 不用回報", name.c_str());
      reached = static_cast<MilestoneMask>(reached & ~by_node);
    }
    const auto phase = static_cast<ProgressPhase>(msg.phase);
    if (phase == ProgressPhase::ARRIVED_WAITING) {
      reached = static_cast<MilestoneMask>(reached | milestoneBit(Milestone::SYNC_REACHED));   // 到了會合點（第二批）
    }
    const ReportCheck check = comm_->reportProgress(msg.task_id, phase, msg.step_index, reached, now);
    if (check != ReportCheck::ACCEPTED) {
      RCLCPP_WARN(get_logger(), "task_progress %s 拒絕（%s）", name.c_str(), toString(check));
      return;
    }
    // 停在 gate（BLOCKED）或在會合點等同伴（ARRIVED_WAITING）：保持正式指派，不計入執行逾時
    assignments_->setBlocked(msg.task_id, phase == ProgressPhase::BLOCKED || phase == ProgressPhase::ARRIVED_WAITING, now);
    std::string names;
    for (const std::string & n : milestoneNames(reached)) {
      names += (names.empty() ? "" : "、") + n;
    }
    RCLCPP_INFO(get_logger(), "task_progress %s：%s、step %u%s%s%s", name.c_str(), toString(phase), msg.step_index,
      names.empty() ? "" : "、新里程碑 ", names.c_str(),
      msg.detail.empty() ? "" : ("（" + msg.detail + "）").c_str());
  }

  // 同組角色的狀況＋我這個角色每一步的 gate：有變化時馬上發、否則每 1 s
  void publishTeammates(double now)
  {
    TeammatesMsg msg;
    const auto & active = assignments_->active();
    const TaskId tid = active ? active->task : 0;
    const auto it = comm_->agent().tasks().find(tid);
    std::string sig;
    if (tid != 0 && it != comm_->agent().tasks().end() && it->second.ext.group_id != 0) {
      const Task & me = it->second;
      if (!gates_ || gates_->task != tid || gates_->revision != me.revision) {
        GateCache cache;
        cache.task = tid;
        cache.revision = me.revision;
        cache.gates = swarm_cbba::parseSpecGates(comm_->taskSpec(tid).value_or(std::string()), me.ext.precedence,
          me.ext.role_index);
        for (const std::string & w : cache.gates.warnings) {
          RCLCPP_WARN(get_logger(), "任務 %s 的 spec：%s", taskName(tid).c_str(), w.c_str());
        }
        for (const auto & g : cache.gates.steps) {
          std::string text;
          for (const WaitFor & w : g.wait_for) {
            text += (text.empty() ? "" : "、") + std::string("role ") + std::to_string(w.role_index) + " " +
              toString(w.milestone);
          }
          RCLCPP_INFO(get_logger(), "任務 %s（role %u）step %u 要等：%s", taskName(tid).c_str(), me.ext.role_index,
            g.step_index, text.c_str());
        }
        gates_ = std::move(cache);
      }
      msg.task_id = tid;
      msg.group_id = me.ext.group_id;
      msg.role_index = me.ext.role_index;
      msg.incident_revision = comm_->incidentRevision(me.ext.group_id);
      if (const auto * inc = comm_->incident(me.ext.group_id)) {
        msg.incident_valid = inc->position_valid;
        msg.incident_position.x = inc->position.x;
        msg.incident_position.y = inc->position.y;
        msg.incident_position.z = inc->position.z;
        msg.incident_track_id = inc->track_id;
      }
      sig += "i" + std::to_string(msg.incident_revision) + ";";
      for (const TaskId t : comm_->groupTasks(me.ext.group_id)) {
        msg.roles.push_back(teammate(t, now));
        TeammateMsg & r = msg.roles.back();
        r.depends_on_me = t != tid && dependsOn(t, me.ext.role_index);
        sig += std::to_string(r.task_id) + ":" + std::to_string(r.status) + ":" + std::to_string(r.holder) + ":" +
          (r.depends_on_me ? "d:" : "") + (r.holder_lost ? "l:" : "") +
          std::to_string(r.phase) + ":" + std::to_string(r.step_index) + ":";
        for (const std::string & m : r.milestones) {
          sig += m + ",";
        }
        sig += ";";
      }
      for (const auto & g : gates_->gates.steps) {
        StepGateMsg sg;
        sg.step_index = g.step_index;
        GateState worst = GateState::OPEN;
        for (const WaitFor & w : g.wait_for) {
          const GateState st = comm_->gateState(tid, w, now);
          if (st != GateState::OPEN) {
            sg.waiting_for.push_back("role " + std::to_string(w.role_index) + ": " + toString(w.milestone) +
              (st == GateState::UNSATISFIABLE ? "（不會滿足）" : ""));
          }
          if (static_cast<int>(st) > static_cast<int>(worst)) {
            worst = st;
          }
        }
        if (!g.sync.empty()) {
          sg.sync = g.sync;
          const swarm_cbba::SyncResult sr = syncGate(me, g, now);
          for (const std::uint8_t r : sr.missing) {
            sg.waiting_for.push_back("sync " + g.sync + ": role " + std::to_string(r));
          }
          sg.timed_out = sr.timed_out;
          if (sr.timed_out && gates_->sync_timeout_logged.insert(g.step_index).second) {
            RCLCPP_WARN(get_logger(), "gate %s step %u：會合點 %s 等了 %u s 還沒到齊，照樣開始（已到的先開始）",
              taskName(tid).c_str(), g.step_index, g.sync.c_str(), static_cast<unsigned>(me.ext.sync_window_s));
          }
          if (static_cast<int>(sr.state) > static_cast<int>(worst)) {
            worst = sr.state;
          }
        }
        sg.state = static_cast<std::uint8_t>(worst);
        const auto prev = gates_->last_state.find(g.step_index);
        if (prev == gates_->last_state.end() || prev->second != sg.state) {
          RCLCPP_INFO(get_logger(), "gate %s step %u：%s%s%s", taskName(tid).c_str(), g.step_index,
            prev == gates_->last_state.end() ? "" : (std::string(toString(static_cast<GateState>(prev->second))) +
            " → ").c_str(), toString(worst), sg.waiting_for.empty() ? "" : ("（等 " + sg.waiting_for.front() + "）").c_str());
          gates_->last_state[g.step_index] = sg.state;
        }
        sig += "g" + std::to_string(sg.step_index) + ":" + std::to_string(sg.state) + (sg.timed_out ? "t" : "") + ";";
        msg.gates.push_back(std::move(sg));
      }
    } else {
      gates_.reset();
    }
    sig = std::to_string(tid) + "|" + sig;
    if (sig != teammates_sig_ || now >= next_teammates_) {
      teammates_sig_ = sig;
      next_teammates_ = now + 1.0;
      teammates_pub_->publish(msg);
    }
  }

  // 執行中的角色回報 incident 更新（第三批）：要是目前 current_task 上、屬於角色組的任務
  void onIncidentUpdate(const IncidentUpdateMsg & msg)
  {
    const double now = wallNow();
    const std::string name = taskName(msg.task_id);
    const auto & active = assignments_->active();
    if (!active || active->task != msg.task_id) {
      RCLCPP_WARN(get_logger(), "incident_update %s 忽略：不是目前 current_task 上的任務", name.c_str());
      return;
    }
    CbbaComm::IncidentProposal p;
    p.task = msg.task_id;
    p.position_valid = msg.position_valid;
    p.position = {msg.position.x, msg.position.y, msg.position.z};
    p.floor = msg.floor;
    p.radius = msg.radius;
    p.track_id = msg.track_id;
    p.declares_localized = msg.declares_localized;
    const ReportCheck check = comm_->proposeIncident(p, now);
    if (check != ReportCheck::ACCEPTED) {
      RCLCPP_WARN(get_logger(), "incident_update %s 拒絕（%s：不是自己保留或執行中的角色組任務）", name.c_str(), toString(check));
      return;
    }
    RCLCPP_INFO(get_logger(), "incident_update %s：提案 (%.1f, %.1f, %.1f)、track %u%s，送閘道驗證%s", name.c_str(),
      msg.position.x, msg.position.y, msg.position.z, msg.track_id, msg.declares_localized ? "、宣告定位" : "",
      msg.detail.empty() ? "" : ("（" + msg.detail + "）").c_str());
  }

  // 提案的結果（機器人）、閘道接受的更新（發 incident_updates 給 Planner）
  void handleIncidents(double now)
  {
    for (const auto & r : comm_->takeIncidentResults()) {
      if (r.accepted) {
        RCLCPP_INFO(get_logger(), "incident 提案 %u 接受：組 %s 的 incident revision %u", r.proposal_seq,
          taskName(r.group_id).c_str(), r.incident_revision);
      } else {
        RCLCPP_WARN(get_logger(), "incident 提案 %u 拒絕（%s）：組 %s 目前 incident revision %u", r.proposal_seq,
          wire::toString(r.reason), taskName(r.group_id).c_str(), r.incident_revision);
      }
    }
    if (!incident_states_pub_) {
      return;
    }
    for (const auto & [group_id, st] : comm_->takeAcceptedIncidents()) {
      IncidentStateMsg m;
      m.group_id = group_id;
      const auto data = gateway_->groups().find(group_id);
      m.incident_id = data != gateway_->groups().end() ? data->second.incident_id : std::string();
      m.incident_revision = st.revision;
      m.position_valid = st.position_valid;
      m.position.x = st.position.x;
      m.position.y = st.position.y;
      m.position.z = st.position.z;
      m.floor = st.floor;
      m.radius = static_cast<float>(st.radius);
      m.track_id = st.track_id;
      m.localized_by = st.localized_by;
      m.proposer = st.proposer;
      m.stamp = toRosTime(now);
      incident_states_pub_->publish(m);
      RCLCPP_INFO(get_logger(), "incident 接受：組 %s（%s）revision %u、(%.1f, %.1f, %.1f)、track %u、提案 %u%s", taskName(group_id).c_str(),
        m.incident_id.c_str(), st.revision, st.position.x, st.position.y, st.position.z, st.track_id, st.proposer,
        st.localized_by != 0 ? "、定位已驗證" : "");
    }
  }

  // 連鎖撤銷（閘道，第三批）：task_orphaned GROUP_BROKEN、有取消角色＋fallback_template 時 FallbackRequest
  void handleGroupFailures(double now)
  {
    if (!gateway_) {
      return;
    }
    for (const GroupEvent & e : gateway_->stepGroups(now)) {
      const auto list = [](const std::vector<std::uint8_t> & roles) {
          std::string text;
          for (const std::uint8_t r : roles) {
            text += (text.empty() ? "" : "、") + std::to_string(r);
          }
          return text.empty() ? std::string("無") : text;
        };
      std::string triggers;
      for (const RecoveryTrigger t : e.triggers) {
        if (t != RecoveryTrigger::NONE) {
          triggers += (triggers.empty() ? "（最初：" : "、") + std::string(toString(t));
        }
      }
      if (!triggers.empty()) {
        triggers += "）";
      }
      const std::string detail = std::string(toString(e.reason)) + triggers + "：role " + list(e.failed_roles) + "；取消 role " +
        list(e.cancelled_roles) + (e.all_or_nothing ? "（all_or_nothing 整組）" : "（依賴失效的角色）") +
        (e.fallback ? "；FallbackRequest " + e.fallback_template : "");
      RCLCPP_WARN(get_logger(), "角色組 %s（%s）失效 #%u：%s", taskName(e.group_id).c_str(), e.incident_id.c_str(),
        e.failure_version, detail.c_str());
      if (!e.failed_tasks.empty()) {
        const auto it = comm_->agent().tasks().find(e.failed_tasks.front());
        if (it != comm_->agent().tasks().end()) {
          publishOrphan(it->second, TaskOrphanedMsg::GROUP_BROKEN, 0.0, detail);
        }
      }
      if (e.fallback) {
        FallbackRequestMsg m;
        m.group_id = e.group_id;
        m.incident_id = e.incident_id;
        m.failure_version = e.failure_version;
        m.fallback_template = e.fallback_template;
        m.reason = static_cast<std::uint8_t>(e.reason);
        m.reason_text = toString(e.reason);
        m.failed_roles = e.failed_roles;
        for (const RecoveryTrigger t : e.triggers) {
          m.recovery_triggers.push_back(static_cast<std::uint8_t>(t));
        }
        m.cancelled_roles = e.cancelled_roles;
        m.all_or_nothing = e.all_or_nothing;
        m.incident_revision = e.incident_revision;
        m.position_valid = e.position_valid;
        m.position.x = e.position.x;
        m.position.y = e.position.y;
        m.position.z = e.position.z;
        m.stamp = toRosTime(now);
        fallback_pub_->publish(m);
        RCLCPP_WARN(get_logger(), "FallbackRequest：組 %s failure_version %u、範本 %s", taskName(e.group_id).c_str(),
          e.failure_version, e.fallback_template.c_str());
      }
    }
  }

  // 會合點（第二批）：同一組裡 spec 有同名會合點的其他角色（還沒收到 TaskSpec 的，有 sync_window_s 就當成要等）
  // 到了沒有；第一個到的時刻（自己或別人，這台第一次看到的時刻）開始算時間窗
  swarm_cbba::SyncResult syncGate(const Task & me, const swarm_cbba::StepGateDef & g, double now)
  {
    std::vector<std::pair<std::uint8_t, swarm_cbba::SyncMember>> others;
    bool someone_arrived = (comm_->milestones(me.id, now) & milestoneBit(Milestone::SYNC_REACHED)) != 0;
    for (const TaskId t : comm_->groupTasks(me.ext.group_id)) {
      if (t == me.id) {
        continue;
      }
      const Task & other = comm_->agent().tasks().at(t);
      bool member = other.ext.sync_window_s > 0;
      if (const auto spec = comm_->taskSpec(t)) {
        SiblingSync & cached = gates_->sibling_syncs[t];
        if (!cached.parsed || cached.revision != other.revision) {   // 每個 revision 解析一次
          cached = SiblingSync{true, other.revision, {}};
          for (const auto & sg : swarm_cbba::parseSpecGates(*spec, 0, other.ext.role_index).steps) {
            if (!sg.sync.empty()) {
              cached.names.insert(sg.sync);
            }
          }
        }
        member = cached.names.count(g.sync) > 0;
      }
      if (!member) {
        continue;
      }
      swarm_cbba::SyncMember m = swarm_cbba::SyncMember::MISSING;
      if (!comm_->taskOpen(t)) {
        m = comm_->closeReason(t) == wire::kCloseDone ? swarm_cbba::SyncMember::ARRIVED : swarm_cbba::SyncMember::EXCLUDED;
      } else if ((comm_->milestones(t, now) & (milestoneBit(Milestone::SYNC_REACHED) |
        milestoneBit(Milestone::COMPLETED))) != 0)
      {
        m = swarm_cbba::SyncMember::ARRIVED;
        someone_arrived = true;
      }
      others.emplace_back(other.ext.role_index, m);
    }
    auto first = gates_->sync_first.find(g.step_index);
    if (someone_arrived && first == gates_->sync_first.end()) {
      first = gates_->sync_first.emplace(g.step_index, now).first;
    }
    return swarm_cbba::evaluateSync(others, first != gates_->sync_first.end() ? std::optional<double>(first->second) :
      std::nullopt, now, me.ext.sync_window_s);
  }

  // 角色 t 在等 role_index 是 role 的角色：A 層 precedence 有它，或 t 的 spec 某一步的 wait_for 指到它（2026-12-02，追蹤交接的「後者」）
  bool dependsOn(TaskId t, std::uint8_t role) const
  {
    const auto it = comm_->agent().tasks().find(t);
    if (it == comm_->agent().tasks().end() || role > 7) {
      return false;
    }
    const Task & task = it->second;
    if ((task.ext.precedence & (1u << role)) != 0) {
      return true;
    }
    const swarm_cbba::SpecGates g = swarm_cbba::parseSpecGates(comm_->taskSpec(t).value_or(std::string()),
      task.ext.precedence, task.ext.role_index);
    for (const auto & s : g.steps) {
      for (const WaitFor & w : s.wait_for) {
        if (w.role_index == role) {
          return true;
        }
      }
    }
    return false;
  }

  TeammateMsg teammate(TaskId t, double now) const
  {
    TeammateMsg m;
    const Task & task = comm_->agent().tasks().at(t);
    m.task_id = t;
    m.role_index = task.ext.role_index;
    m.optional = task.ext.optional;
    const Assignment a = comm_->assignment(t);
    const bool locking = isLocking(a.state);
    if (comm_->taskOpen(t)) {
      m.status = locking ? TeammateMsg::STATUS_ASSIGNED : TeammateMsg::STATUS_OPEN;
    } else {
      const auto reason = comm_->closeReason(t);
      m.status = reason == wire::kCloseDone ? TeammateMsg::STATUS_DONE :
        reason == wire::kCloseOptionalDropped ? TeammateMsg::STATUS_SKIPPED :
        reason == wire::kCloseExpired ? TeammateMsg::STATUS_EXPIRED : TeammateMsg::STATUS_CANCELLED;
    }
    m.holder = locking ? a.assignee : 0;
    // 執行者失聯（2026-12-13，追蹤交接：失聯的角色不等）：鎖著、但持有者 s 超過 lost_timeout 沒更新
    if (m.holder != 0 && m.holder != agent_id_) {
      const auto lost = comm_->lockedByLostAgents(now);
      m.holder_lost = std::find(lost.begin(), lost.end(), std::make_pair(t, static_cast<AgentId>(m.holder))) != lost.end();
    }
    m.phase = m.status == TeammateMsg::STATUS_DONE ? TaskProgressMsg::PHASE_DONE : TaskProgressMsg::PHASE_UNKNOWN;
    m.step_index = TaskProgressMsg::STEP_UNKNOWN;
    const ProgressRecord * p = comm_->progress(t);
    if (p != nullptr && m.status != TeammateMsg::STATUS_DONE && p->assign_version >= a.version) {
      m.phase = static_cast<std::uint8_t>(p->phase);
      m.step_index = p->step_index;
    }
    if (p != nullptr) {
      m.updated = toRosTime(p->updated);
    }
    m.milestones = milestoneNames(comm_->milestones(t, now));
    if (m.holder != 0) {
      if (const auto pos = comm_->agentPosition(m.holder)) {
        m.position_valid = true;
        m.position.x = pos->x;
        m.position.y = pos->y;
        m.position.z = pos->z;
      }
    }
    return m;
  }

  // ===========================================================================
  // 偵測（2-1b M0 第 5 步，2026-11-14）
  // ===========================================================================
  void onDetection(const DetectionMsg & msg)
  {
    const double now = wallNow();
    Detection d;
    d.detector = msg.detector;
    d.source = msg.source;
    d.label = msg.label;
    d.t = fromRosTime(msg.t);
    if (!(d.t > 0.0)) {
      d.t = now;   // 偵測器沒填時刻：用收到的時刻
    }
    d.score = msg.score;
    d.bbox = {msg.bbox[0], msg.bbox[1], msg.bbox[2], msg.bbox[3]};
    d.track_id = msg.track_id;
    d.position_valid = msg.position_valid;
    d.position = {msg.position.x, msg.position.y, msg.position.z};
    d.floor = msg.floor;
    d.attrs = msg.attrs;
    if (!comm_->addDetection(d, now)) {
      RCLCPP_WARN(get_logger(), "偵測 %s/%s 拒收：detector、source、label 要 ≤ 64 B，attrs ≤ 900 B",
        msg.detector.c_str(), msg.label.c_str());
      return;
    }
    if (!gateway_ && !comm_->gatewayOnline(now)) {
      RCLCPP_INFO(get_logger(), "偵測 %s/%s（%.1f, %.1f）：閘道斷線，暫存（%zu 筆，其中斷線期間 %zu 筆）",
        msg.detector.c_str(), msg.label.c_str(), d.position.x, d.position.y,
        comm_->detectionsPending(), comm_->detectionsBuffered());
    }
  }

  // 機器人：閘道斷線、恢復時印一行；閘道：收到的新偵測發 detections
  void handleDetections(double now)
  {
    if (gateway_) {
      for (const ReceivedDetection & r : comm_->takeDetections()) {
        DetectionMsg m;
        const Detection & d = r.detection;
        m.t = toRosTime(d.t);
        m.detector = d.detector;
        m.source = d.source;
        m.label = d.label;
        m.score = static_cast<float>(d.score);
        m.bbox = {d.bbox[0], d.bbox[1], d.bbox[2], d.bbox[3]};
        m.track_id = d.track_id;
        m.position_valid = d.position_valid;
        m.position.x = d.position.x;
        m.position.y = d.position.y;
        m.position.z = d.position.z;
        m.floor = d.floor;
        m.attrs = d.attrs;
        m.agent_id = r.agent;
        m.detection_seq = r.seq;
        m.buffered = r.buffered;
        m.received = toRosTime(r.received_at);
        detections_pub_->publish(m);
        RCLCPP_INFO(get_logger(), "偵測 agent %u #%u：%s/%s score %.2f（%.1f, %.1f, %.1f）%s，偵測後 %.2f s 收到",
          r.agent, r.seq, d.detector.c_str(), d.label.c_str(), d.score, d.position.x, d.position.y, d.position.z,
          r.buffered ? "，斷線期間暫存的" : "", r.received_at - d.t);
      }
      return;
    }
    const bool online = comm_->gatewayOnline(now);
    if (online != gateway_online_) {
      gateway_online_ = online;
      if (online) {
        RCLCPP_INFO(get_logger(), "閘道在線%s", comm_->detectionsPending() > 0 ?
          ("：送出暫存的 " + std::to_string(comm_->detectionsPending()) + " 筆偵測").c_str() : "");
      } else {
        RCLCPP_WARN(get_logger(), "閘道斷線（%.1f s 沒聽到）：新的偵測暫存，恢復後送出；已知的任務照常",
          comm_->config().gateway_timeout);
      }
    }
    const int evicted = comm_->stats().detections_evicted;
    if (evicted != last_evicted_) {
      RCLCPP_WARN(get_logger(), "偵測暫存滿了（detection_buffer %zu）：丟掉最舊的 %d 筆",
        comm_->config().detection.capacity, evicted - last_evicted_);
      last_evicted_ = evicted;
    }
  }

  // 閘道注入（InjectTask.srv → cbba_core::Gateway）
  void onInject(const InjectTaskSrv::Request & req, InjectTaskSrv::Response & res)
  {
    const double now = wallNow();
    InjectRequest in;
    in.incident_id = req.incident_id;
    in.role = req.role;
    in.revision = req.revision;
    Task & t = in.task;
    t.platform = req.platform;
    std::string bad;
    const auto caps = parseCapabilities(req.required_capabilities, &bad);
    InjectResult r;
    if (!caps) {
      r.reason = "不認得的能力 \"" + bad + "\"";
    } else {
      t.required_caps = *caps;
      t.priority = req.priority;
      t.position = {req.position.x, req.position.y, req.position.z};
      t.value = req.value;
      t.duration_sec = req.service_time_s;
      TaskExt & e = t.ext;
      e.floor = req.floor;
      e.deadline_hard = req.deadline_hard;
      e.half_life_s = req.half_life_s;
      e.can_preempt = req.can_preempt;
      e.preempt_margin_pct = req.preempt_margin_pct;
      e.commit_radius = req.commit_radius;
      e.min_battery_reserve = req.min_battery_reserve;
      e.role_index = req.role_index;
      e.role_count = req.role_count;
      e.optional = req.optional;
      e.all_or_nothing = req.all_or_nothing;
      e.skip_satisfies = req.skip_satisfies;
      e.precedence = req.precedence;
      e.sync_window_s = req.sync_window_s;
      e.optional_no_capable_s = req.optional_no_capable_s;
      e.optional_unassigned_s = req.optional_unassigned_s;
      in.deadline_sec = req.deadline_sec;
      in.release_sec = req.release_sec;
      in.expires_sec = req.expires_sec;
      in.spec = req.spec;
      e.distinct_agent_set = req.distinct_agent_set;
      e.zone_policy_id = req.zone_policy_id;
      in.fallback_template = req.fallback_template;
      in.incident_revision = req.incident_revision;
      // 識別、語意、空間（任務欄位補齊第一批）：名稱 → 編號，寫進 spec 最上層
      TaskMeta & m = in.meta;
      m.incident_id = req.incident_id;
      m.role = req.role;
      m.source = static_cast<TaskSource>(req.source);
      m.event_type = req.event_type;
      m.task_type = req.task_type;
      m.description = req.description;
      m.target_kind = static_cast<TargetKind>(req.target_kind);
      m.target = {req.target.x, req.target.y, req.target.z};
      m.track_id = req.track_id;
      m.uncertainty_m = req.uncertainty_m;
      m.standoff_m = req.standoff_m;
      m.evidence_uri = req.evidence_uri;
      m.evidence_confidence = req.evidence_confidence;
      std::string why = resolveSemantics(m);
      if (why.empty()) {
        why = checkEvidence(req);
      }
      if (why.empty()) {
        why = checkMeta(m, t.position);   // 先檢查，組 spec 的錯誤訊息才不會蓋掉欄位的錯
      }
      // TaskSpec 的檢查（任務欄位補齊 10）：有錯就不注入；警告回給規劃器
      std::vector<std::string> approval_reasons;
      if (why.empty() && registry_) {
        const swarm_cbba::SpecValidation v = swarm_cbba::validateSpec(req.spec, *registry_, site_ ? &*site_ : nullptr,
          req.platform, req.role_index, req.role_count, spec_options_);
        why = v.summary();
        for (const auto & w : v.warnings) {
          res.warnings.push_back(w.code + "：" + w.message + (w.path.empty() ? "" : "（" + w.path + "）"));
          if (w.code == "PLATFORM_NOT_SUPPORTED") {
            RCLCPP_WARN(get_logger(), "注入 %s/%s：%s", req.incident_id.c_str(), req.role.c_str(), w.message.c_str());
          }
        }
        if (approval_policy_ != "none") {
          for (const auto & a : v.high_risk_actions) {
            approval_reasons.push_back("高風險動作 " + a);
          }
          if (approval_policy_ == "strict") {
            for (const auto & a : v.unverified_actions) {
              approval_reasons.push_back("實作還沒 field_verified：" + a);
            }
          }
        }
        if (const swarm_cbba::EventType * e = m.event_type.empty() ? nullptr : registry_->eventType(m.event_type);
          e != nullptr && e->requires_approval && approval_policy_ != "none")
        {
          approval_reasons.push_back("事件類型 " + e->name + " 要核准");
        }
      }
      if (req.requires_approval && approval_policy_ != "none") {
        approval_reasons.insert(approval_reasons.begin(), "規劃器要求核准");
      }
      if (why.empty()) {
        if (const auto spec = swarm_cbba::composeSpec(req.spec, m, t.position, req.floor, &why)) {
          in.spec = *spec;
        }
      }
      const auto known = gateway_->injected().find({req.incident_id, req.role});
      const bool already = known != gateway_->injected().end() && known->second.revision == req.revision;
      if (why.empty()) {
        publishEvidence(req, now);   // 等核准的也記：證據和要不要派是兩回事
      }
      if (!why.empty()) {
        r.reason = why;
      } else if (!approval_reasons.empty() && !already) {
        // 核准前不建 CBBA 任務（任務欄位補齊 12）
        const auto p = approvals_.propose(in, approval_reasons, now);
        res.accepted = true;
        res.duplicate = p.duplicate;
        res.waiting_approval = true;
        res.approval_id = p.id;
        res.event_type_id = m.event_type_id;
        res.task_type_id = m.task_type_id;
        res.role_id = m.role_id;
        std::string reasons;
        for (const auto & s : approval_reasons) {
          reasons += (reasons.empty() ? "" : "、") + s;
        }
        RCLCPP_WARN(get_logger(), "注入 %s/%s rev %u%s：等值班核准（核准單 %u%s；%s）", req.incident_id.c_str(),
          req.role.c_str(), req.revision, semanticLabel(m).c_str(), p.id, p.duplicate ? "，重送" : "", reasons.c_str());
        publishApprovals(now);
        return;
      } else {
        r = gateway_->inject(in, now);
      }
    }
    res.accepted = r.status != InjectStatus::REJECTED;
    res.duplicate = r.status == InjectStatus::DUPLICATE;
    res.reason = r.reason;
    res.task_id = r.task_id;
    res.group_id = r.group_id;
    res.revision = r.revision;
    res.event_type_id = in.meta.event_type_id;
    res.task_type_id = in.meta.task_type_id;
    res.role_id = in.meta.role_id;
    const std::string key = req.incident_id + (req.role.empty() ? "" : "/" + req.role) + " rev " +
      std::to_string(req.revision) + semanticLabel(in.meta);
    if (r.status == InjectStatus::CREATED) {
      RCLCPP_INFO(get_logger(), "注入 %s → 任務 %s%s：%s P%u (%.1f, %.1f, %.1f) 能力 %s%s",
        key.c_str(), taskName(r.task_id).c_str(),
        r.group_id != 0 ? (" 組 " + taskName(r.group_id)).c_str() : "",
        platformName(t.platform), static_cast<unsigned>(t.priority), t.position.x, t.position.y, t.position.z,
        capabilitiesToString(t.required_caps).c_str(),
        in.spec.empty() ? "" : ("，TaskSpec " + std::to_string(in.spec.size()) + " B").c_str());
    } else if (r.status == InjectStatus::REVISED) {
      RCLCPP_INFO(get_logger(), "注入 %s → 任務 %s 改版：%s P%u (%.1f, %.1f, %.1f) 能力 %s%s", key.c_str(),
        taskName(r.task_id).c_str(), platformName(t.platform), static_cast<unsigned>(t.priority),
        t.position.x, t.position.y, t.position.z, capabilitiesToString(t.required_caps).c_str(),
        in.spec.empty() ? "" : ("，TaskSpec " + std::to_string(in.spec.size()) + " B").c_str());
    } else if (r.status == InjectStatus::DUPLICATE) {
      RCLCPP_INFO(get_logger(), "注入 %s：重複，沿用任務 %s", key.c_str(), taskName(r.task_id).c_str());
    } else {
      RCLCPP_WARN(get_logger(), "注入 %s 拒絕：%s", key.c_str(), r.reason.c_str());
    }
  }

  // ---------- 任務欄位補齊第一批（2026-11-17） ----------
  // 名稱 → 編號（註冊表的 event_types.yaml、task_types.yaml）。有註冊表時不認得的名稱拒絕；沒有時編號 0
  std::string resolveSemantics(TaskMeta & m) const
  {
    if (!registry_) {
      return {};
    }
    if (!m.event_type.empty()) {
      const swarm_cbba::EventType * e = registry_->eventType(m.event_type);
      if (e == nullptr) {
        return "不認得的 event_type \"" + m.event_type + "\"（不在 event_types.yaml）";
      }
      m.event_type_id = e->id;
    }
    if (!m.task_type.empty()) {
      const swarm_cbba::SemanticEntry * e = registry_->taskType(m.task_type);
      if (e == nullptr) {
        return "不認得的 task_type \"" + m.task_type + "\"（不在 task_types.yaml）";
      }
      m.task_type_id = e->id;
    }
    if (!m.role.empty()) {
      const swarm_cbba::SemanticEntry * e = registry_->role(m.role);
      if (e == nullptr) {
        return "不認得的 role \"" + m.role + "\"（不在 task_types.yaml 的 roles）";
      }
      m.role_id = e->id;
    }
    return {};
  }

  // log 用：「（perimeter_intrusion#1／confirm_intrusion#4／front#2，來源 VMS）」；都沒有時空字串
  static std::string semanticLabel(const TaskMeta & m)
  {
    std::string out;
    const auto add = [&out](const std::string & name, std::uint16_t id) {
        if (!name.empty()) {
          out += (out.empty() ? "" : "／") + name + "#" + std::to_string(id);
        }
      };
    add(m.event_type, m.event_type_id);
    add(m.task_type, m.task_type_id);
    add(m.role, m.role_id);
    if (m.source != TaskSource::UNKNOWN) {
      out += std::string(out.empty() ? "" : "，") + "來源 " + toString(m.source);
    }
    return out.empty() ? std::string() : "（" + out + "）";
  }

  // 閘道啟動時讀回對照表（沒有檔案 = 第一次啟動）。格式不對：警告、不讀（不拒絕啟動：最壞是重開前的事件變成新任務）
  void loadGatewayState(double now)
  {
    if (gateway_state_file_.empty()) {
      return;
    }
    std::ifstream in(gateway_state_file_);
    if (!in) {
      RCLCPP_INFO(get_logger(), "閘道對照表 %s 還沒有（第一次啟動）", gateway_state_file_.c_str());
      return;
    }
    const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    std::string error;
    if (!gateway_->loadState(text, now, &error)) {
      RCLCPP_WARN(get_logger(), "閘道對照表 %s 讀不了（%s）：不沿用，重開前的事件再注入會變成新任務",
        gateway_state_file_.c_str(), error.c_str());
      return;
    }
    gateway_state_saved_ = text;
    RCLCPP_INFO(get_logger(), "閘道對照表 %s：讀回 %zu 筆，任務從鄰居補回來之前（最多 %.0f s）同一個事件的注入先拒絕",
      gateway_state_file_.c_str(), gateway_->injected().size(), gateway_->config().restore_confirm);
  }

  // 內容變了才寫（先寫暫存檔再 rename）；讀回卻等不到任務補回來而丟掉的對照印出來
  void saveGatewayState()
  {
    if (!gateway_) {
      return;
    }
    for (const auto & [incident, role] : gateway_->takePurged()) {
      RCLCPP_WARN(get_logger(), "閘道對照表：%s%s 的任務全隊都不記得了（整隊重開？），丟掉這筆，之後再注入是新任務",
        incident.c_str(), role.empty() ? "" : ("/" + role).c_str());
    }
    if (gateway_state_file_.empty()) {
      return;
    }
    const std::string text = gateway_->saveState();
    if (text == gateway_state_saved_) {
      return;
    }
    std::error_code ec;
    std::filesystem::create_directories(std::filesystem::path(gateway_state_file_).parent_path(), ec);
    const std::string tmp = gateway_state_file_ + ".tmp";
    {
      std::ofstream out(tmp, std::ios::trunc);
      out << text;
      out.flush();
      if (!out) {
        RCLCPP_WARN(get_logger(), "閘道對照表寫不進 %s", tmp.c_str());
        return;
      }
    }
    std::filesystem::rename(tmp, gateway_state_file_, ec);
    if (ec) {
      RCLCPP_WARN(get_logger(), "閘道對照表 rename 失敗：%s", ec.message().c_str());
      return;
    }
    gateway_state_saved_ = text;
  }

  // 機器人：TaskSpec 的主版本不是這版認得的（kRoleSpecSchemaMajor）→ 警告一次（BT 照自己的規則處理；沒寫 = 1.0 以前的）
  void warnSpecSchema(TaskId id, const std::string & spec)
  {
    if (spec.empty() || schema_warned_.count(id) > 0) {
      return;
    }
    const std::string version = swarm_cbba::specSchemaVersion(spec);
    if (version.empty()) {
      return;
    }
    const auto major = specSchemaMajor(version);
    if (!major || *major != kRoleSpecSchemaMajor) {
      schema_warned_.insert(id);
      RCLCPP_WARN(get_logger(), "任務 %s 的 TaskSpec schema_version %s 這版不認得（認得 %u.x）：BT 可能不能執行",
        taskName(id).c_str(), version.c_str(), static_cast<unsigned>(kRoleSpecSchemaMajor));
    }
  }

  // ---------- 核准（任務欄位補齊 12，2026-11-18） ----------
  void onApprove(const ApproveTaskSrv::Request & req, ApproveTaskSrv::Response & res)
  {
    const double now = wallNow();
    std::string error;
    const auto ids = approvals_.decide(req.approval_id, req.incident_id, req.approve, req.operator_name, req.note, now,
        &error);
    res.ok = !ids.empty();
    res.reason = error;
    for (const std::uint32_t id : ids) {
      res.approval_ids.push_back(id);
      TaskId task = 0;
      if (req.approve) {
        std::string why;
        const auto in = approvals_.injectable(id, now, &why);
        if (!in) {
          approvals_.markFailed(id, ApprovalState::EXPIRED, why, now);
        } else {
          const InjectResult r = gateway_->inject(*in, now);
          if (r.status == InjectStatus::REJECTED) {
            approvals_.markFailed(id, ApprovalState::REJECTED, "核准後注入失敗：" + r.reason, now);
          } else {
            approvals_.markInjected(id, r, now);
            task = r.task_id;
          }
        }
      }
      res.task_ids.push_back(task);
      const ApprovalRecord * rec = approvals_.find(id);
      RCLCPP_INFO(get_logger(), "核准單 %u（%s/%s rev %u）：%s by %s%s%s", id, rec->request.incident_id.c_str(),
        rec->request.role.c_str(), rec->request.revision, toString(rec->state), req.operator_name.c_str(),
        task != 0 ? (" → 任務 " + taskName(task)).c_str() : "", rec->note.empty() ? "" : ("（" + rec->note + "）").c_str());
    }
    if (!res.ok) {
      RCLCPP_WARN(get_logger(), "approve_task：%s", error.c_str());
    }
    publishApprovals(now);
  }

  // 狀態變化：發 approvals、附加稽核紀錄（一行一筆，tab 分隔：時刻、單號、狀態、事件、角色、revision、操作者、任務、原因、備註）
  void publishApprovals(double now)
  {
    if (!approvals_pub_) {
      return;
    }
    approvals_.expire(now);
    const auto changes = approvals_.takeChanges();
    if (changes.empty()) {
      return;
    }
    std::ofstream log;
    if (!approvals_log_.empty()) {
      std::error_code ec;
      std::filesystem::create_directories(std::filesystem::path(approvals_log_).parent_path(), ec);
      log.open(approvals_log_, std::ios::app);
    }
    for (const auto & [id, state] : changes) {
      const ApprovalRecord * r = approvals_.find(id);
      ApprovalStateMsg m;
      m.approval_id = id;
      m.state = static_cast<std::uint8_t>(state);
      m.incident_id = r->request.incident_id;
      m.role = r->request.role;
      m.revision = r->request.revision;
      m.reasons = r->reasons;
      m.operator_name = r->operator_name;
      m.note = r->note;
      m.task_id = r->task_id;
      m.group_id = r->group_id;
      m.stamp = toRosTime(now);
      approvals_pub_->publish(m);
      if (state == ApprovalState::EXPIRED) {
        RCLCPP_WARN(get_logger(), "核准單 %u（%s）過期：%s", id, r->request.incident_id.c_str(), r->note.c_str());
      }
      if (log) {
        std::string reasons;
        for (const auto & s : r->reasons) {
          reasons += (reasons.empty() ? "" : "；") + s;
        }
        char stamp[32];
        std::snprintf(stamp, sizeof(stamp), "%.3f", now);
        log << stamp << "\t" << id << "\t" << toString(state) << "\t" << r->request.incident_id << "\t" <<
          r->request.role << "\t" << r->request.revision << "\t" << r->operator_name << "\t" <<
          (r->task_id != 0 ? taskName(r->task_id) : std::string("-")) << "\t" << reasons << "\t" << r->note << "\n";
      }
    }
    if (!approvals_log_.empty() && !log) {
      RCLCPP_WARN(get_logger(), "核准紀錄寫不進 %s", approvals_log_.c_str());
    }
  }

  // ---------- 回報與證據（任務欄位補齊 11、03，2026-11-18） ----------
  // UTF-8 安全的截斷（不切在多位元組字元中間）
  static std::string clip(const std::string & s, std::size_t max)
  {
    if (s.size() <= max) {
      return s;
    }
    std::size_t n = max;
    while (n > 0 && (static_cast<unsigned char>(s[n]) & 0xC0) == 0x80) {
      --n;
    }
    return s.substr(0, n);
  }

  // 執行者：BT 的結果（被接受的）送閘道。附件超過 8 個、太長的 URI 丟掉並警告（不影響任務的狀態）
  void sendReport(const TaskResultMsg & msg, std::uint64_t version, double now)
  {
    TaskReport r;
    r.task = msg.task_id;
    const auto it = comm_->agent().tasks().find(msg.task_id);
    r.revision = it != comm_->agent().tasks().end() ? it->second.revision : 0;
    r.assign_version = version;
    r.t = now;
    r.success = msg.success;
    r.completed_steps = msg.completed_steps;
    r.position_valid = msg.final_position_valid;
    r.final_position = {msg.final_position.x, msg.final_position.y, msg.final_position.z};
    r.failure_code = clip(msg.failure_code, wire::kMaxReportCode);
    r.detail = clip(msg.detail, wire::kMaxReportDetail);
    r.findings_uri = msg.findings_uri.size() <= wire::kMaxReportUri ? msg.findings_uri : std::string();
    std::size_t dropped = msg.findings_uri.size() > wire::kMaxReportUri ? 1 : 0;
    for (const std::string & a : msg.attachments) {
      TaskReport trial = r;
      trial.attachments.push_back(a);
      if (a.size() <= wire::kMaxReportUri && r.attachments.size() < wire::kMaxReportAttachments && validTaskReport(trial)) {
        r.attachments.push_back(a);
      } else {
        ++dropped;
      }
    }
    if (dropped > 0) {
      RCLCPP_WARN(get_logger(), "任務 %s 的結果：%zu 個 URI 太長或太多（附件最多 8 個、每個 ≤ 512 B、整筆 ≤ 1200 B），沒送閘道",
        taskName(msg.task_id).c_str(), dropped);
    }
    if (!comm_->addReport(r, now)) {
      RCLCPP_WARN(get_logger(), "任務 %s 的結果不合法，沒送閘道", taskName(msg.task_id).c_str());
    } else if (!gateway_ && !comm_->gatewayOnline(now)) {
      RCLCPP_WARN(get_logger(), "任務 %s 的結果：閘道斷線，先暫存（%zu 筆），恢復後送出", taskName(msg.task_id).c_str(),
        comm_->reportsPending());
    }
  }

  // 閘道：收到的結果 → task_reports、紀錄檔（一行一筆，tab 分隔）
  void handleReports(double now)
  {
    if (!reports_pub_) {
      return;
    }
    const auto reports = comm_->takeReports();
    if (reports.empty()) {
      return;
    }
    std::ofstream log;
    if (!reports_log_.empty()) {
      std::error_code ec;
      std::filesystem::create_directories(std::filesystem::path(reports_log_).parent_path(), ec);
      log.open(reports_log_, std::ios::app);
    }
    for (const ReceivedReport & rr : reports) {
      const TaskReport & r = rr.report;
      TaskReportMsg m;
      m.task_id = r.task;
      m.revision = r.revision;
      m.assign_version = r.assign_version;
      m.agent_id = rr.agent;
      if (const auto * known = gateway_->findTask(r.task)) {
        m.incident_id = known->meta.incident_id;
      }
      m.success = r.success;
      m.failure_code = r.failure_code;
      m.detail = r.detail;
      m.completed_steps = r.completed_steps;
      m.findings_uri = r.findings_uri;
      m.attachments = r.attachments;
      m.final_position_valid = r.position_valid;
      m.final_position.x = r.final_position.x;
      m.final_position.y = r.final_position.y;
      m.final_position.z = r.final_position.z;
      m.buffered = rr.buffered;
      const swarm_cbba::ReportPolicy policy = swarm_cbba::specReportPolicy(comm_->taskSpec(r.task).value_or(std::string()));
      m.channels = policy.channels;
      m.missing_findings = r.success && !policy.required_findings.empty() && r.findings_uri.empty() &&
        r.attachments.empty();
      m.reported = toRosTime(r.t);
      m.received = toRosTime(now);
      reports_pub_->publish(m);
      RCLCPP_INFO(get_logger(), "結果：%s 由 %u %s%s，做完 %u 步、附件 %zu 個%s%s", taskName(r.task).c_str(), rr.agent,
        r.success ? "成功" : ("失敗 " + r.failure_code).c_str(), rr.buffered ? "（斷線時暫存）" : "", r.completed_steps,
        r.attachments.size(), m.missing_findings ? "；警告：report_policy 要 findings 卻沒有" : "",
        m.channels.empty() ? "" : "；回寫頻道已列在 channels");
      if (log) {
        std::string attachments;
        for (const auto & a : r.attachments) {
          attachments += (attachments.empty() ? "" : " ") + a;
        }
        char stamp[32];
        std::snprintf(stamp, sizeof(stamp), "%.3f", now);
        log << stamp << "\t" << taskName(r.task) << "\t" << m.incident_id << "\t" << rr.agent << "\t" <<
          (r.success ? "SUCCESS" : "FAILED") << "\t" << r.failure_code << "\t" << r.completed_steps << "\t" <<
          r.findings_uri << "\t" << attachments << "\t" << r.detail << "\n";
      }
    }
  }

  // 證據（任務欄位補齊 03）：URI 的格式、camera_ids 的數量與長度
  static std::string checkEvidence(const InjectTaskSrv::Request & req)
  {
    for (const std::string * uri : {&req.snapshot_uri, &req.clip_uri, &req.vlm_result_uri}) {
      if (!validEvidenceUri(*uri)) {
        return "證據的 URI「" + clip(*uri, 80) + "」要是 evidence://、https://、http://、s3://、file:// 開頭、≤ 512 B、沒有空白";
      }
    }
    if (req.camera_ids.size() > 16) {
      return "camera_ids 最多 16 個";
    }
    for (const std::string & c : req.camera_ids) {
      if (c.empty() || c.size() > 64) {
        return "camera_ids 每個要是 1～64 B";
      }
    }
    return {};
  }

  // 閘道：事件的證據紀錄（內容變了才發、才寫）。不複製影像，只記參照
  void publishEvidence(const InjectTaskSrv::Request & req, double now)
  {
    if (!evidence_pub_ || (req.evidence_uri.empty() && req.camera_ids.empty() && req.snapshot_uri.empty() &&
      req.clip_uri.empty() && req.vlm_result_uri.empty()))
    {
      return;
    }
    std::string cameras;
    for (const auto & c : req.camera_ids) {
      cameras += (cameras.empty() ? "" : ",") + c;
    }
    char confidence[16];
    std::snprintf(confidence, sizeof(confidence), "%.3f", req.evidence_confidence);
    const std::string line = req.incident_id + "\t" + cameras + "\t" + confidence + "\t" + req.evidence_uri + "\t" +
      req.snapshot_uri + "\t" + req.clip_uri + "\t" + req.vlm_result_uri;
    auto & last = evidence_last_[req.incident_id];
    if (last == line) {
      return;
    }
    last = line;
    IncidentEvidenceMsg m;
    m.incident_id = req.incident_id;
    m.camera_ids = req.camera_ids;
    m.confidence = req.evidence_confidence;
    m.evidence_uri = req.evidence_uri;
    m.snapshot_uri = req.snapshot_uri;
    m.clip_uri = req.clip_uri;
    m.vlm_result_uri = req.vlm_result_uri;
    m.stamp = toRosTime(now);
    evidence_pub_->publish(m);
    RCLCPP_INFO(get_logger(), "證據：事件 %s（信心 %s，攝影機 %s）%s", req.incident_id.c_str(), confidence,
      cameras.empty() ? "無" : cameras.c_str(), req.evidence_uri.c_str());
    if (!evidence_log_.empty()) {
      std::error_code ec;
      std::filesystem::create_directories(std::filesystem::path(evidence_log_).parent_path(), ec);
      std::ofstream log(evidence_log_, std::ios::app);
      char stamp[32];
      std::snprintf(stamp, sizeof(stamp), "%.3f", now);
      log << stamp << "\t" << line << "\n";
    }
  }

  // 任務層級的逾時（任務欄位補齊 10）：當成 BT 回報 E_TIMEOUT 的失敗（釋放、TRANSIENT 排除），current_task 會換掉
  void handleTimeouts()
  {
    for (const TaskId t : assignments_->takeTimedOut()) {
      TaskResultMsg msg;
      msg.task_id = t;
      msg.success = false;
      msg.detail = "TASK_TIMEOUT";
      msg.reason = TaskResultMsg::TRANSIENT;
      msg.failure_code = "E_TIMEOUT";
      onTaskResult(msg);
    }
  }

  // 單獨 P0 任務沒人得標（閘道，任務欄位補齊 07）：task_orphaned P0_UNASSIGNED；有 fallback_template 時發 FallbackRequest
  void handleWatchdog(double now)
  {
    if (!gateway_) {
      return;
    }
    for (const UnassignedP0 & w : gateway_->stepWatchdog(now)) {
      const auto it = comm_->agent().tasks().find(w.task);
      if (it == comm_->agent().tasks().end()) {
        continue;
      }
      const std::uint32_t version = ++p0_fallback_version_[w.task];
      const std::string detail = "P0 任務 " + std::to_string(static_cast<int>(w.waited)) + " s 沒有得標者也沒有正式指派" +
        (w.fallback_template.empty() ? std::string("（沒有 fallback_template，只告警）") :
        "；FallbackRequest " + w.fallback_template + " #" + std::to_string(version));
      RCLCPP_WARN(get_logger(), "看門狗：%s（%s）%s", taskName(w.task).c_str(), w.incident_id.c_str(), detail.c_str());
      publishOrphan(it->second, TaskOrphanedMsg::P0_UNASSIGNED, w.waited, detail);
      if (!w.fallback_template.empty()) {
        FallbackRequestMsg m;
        m.task_id = w.task;
        m.incident_id = w.incident_id;
        m.failure_version = version;
        m.fallback_template = w.fallback_template;
        m.reason = FallbackRequestMsg::P0_UNASSIGNED;
        m.reason_text = "單獨 P0 任務沒人得標";
        m.position_valid = true;
        m.position.x = it->second.position.x;
        m.position.y = it->second.position.y;
        m.position.z = it->second.position.z;
        m.stamp = toRosTime(now);
        fallback_pub_->publish(m);
      }
    }
  }

  // 區域註冊表的告警（任務欄位補齊 05）：log＋zone_warning 話題（std_msgs/String），照常出價
  void handleZoneWarnings()
  {
    for (const CbbaComm::ZoneWarning & w : comm_->takeZoneWarnings()) {
      std::string text = "任務 " + taskName(w.task) + " rev " + std::to_string(w.revision) + "：";
      if (w.version_mismatch) {
        text += "區域註冊表版本 " + std::to_string(w.task_version) + "（建立者）≠ 本機 " +
          (w.local_version == 0 ? std::string("沒有（site_dir 沒給）") : std::to_string(w.local_version));
      }
      if (w.unknown_policy) {
        text += std::string(w.version_mismatch ? "；" : "") + "zone_policy_id " + std::to_string(w.policy) +
          " 本機不認得（只套用區域的 no_entry）";
      }
      RCLCPP_WARN(get_logger(), "區域：%s。照常出價（第一階段只告警）", text.c_str());
      std_msgs::msg::String m;
      m.data = text;
      zone_warning_pub_->publish(m);
    }
  }

  // 時鐘偏差（任務欄位補齊 06，cbba_core/doc/protocol.md 第九節）：絕對時刻（release、deadline、expires、建立時刻、
  // 時間戳 s）都照建立者或傳送者的時鐘，偏差會直接平移這些時刻。只告警（log），不改行為；要靠 chrony 對時
  void handleClockSkew()
  {
    for (const auto & [agent, skew] : comm_->takeSkewWarnings()) {
      RCLCPP_WARN(get_logger(), "時鐘：機號 %u 的時鐘比本機%s %.2f s（含網路延遲；告警值 %.2f s）。"
        "release、期限、expires、失聯判定都會跟著偏，請檢查 chrony", static_cast<unsigned>(agent),
        skew > 0.0 ? "快" : "慢", std::fabs(skew), clock_skew_warn_);
    }
  }

  // 能力恢復（任務欄位補齊 08，2026-11-18）：E_HW 標成故障的能力，BT／維修確認好了發 capability_restored（能力名稱）放回來；
  // 2026-12-12 起也可以由值班從閘道下達（CAPABILITY_RESTORE）
  void onCapabilityRestored(const std_msgs::msg::String & msg)
  {
    const auto cap = capabilityFromName(msg.data);
    if (!cap) {
      RCLCPP_WARN(get_logger(), "capability_restored：不認得的能力「%s」", msg.data.c_str());
      return;
    }
    restoreLocalCapability(*cap, "capability_restored");
  }

  void restoreLocalCapability(Capability cap, const char * source)
  {
    if ((state_.failed_caps & capBit(cap)) == 0) {
      RCLCPP_INFO(get_logger(), "%s：%s 本來就沒有標成故障", source, capabilityName(cap));
      return;
    }
    state_.failed_caps &= ~capBit(cap);
    RCLCPP_INFO(get_logger(), "能力 %s 恢復（%s）：之後可以對需要它的任務出價；可用能力 %s", capabilityName(cap), source,
      capabilitiesToString(availableCaps(state_)).c_str());
    updateSupportedActions(wallNow());
  }

  // 閘道：值班下達「這台的這個能力修好了」（2026-12-12）
  void onRestoreCapability(const RestoreCapabilitySrv::Request & req, RestoreCapabilitySrv::Response & res)
  {
    const auto cap = capabilityFromName(req.capability);
    if (!cap) {
      res.accepted = false;
      res.detail = "不認得的能力「" + req.capability + "」（tools.yaml 的 name）";
      return;
    }
    res.accepted = comm_->restoreCapability(req.agent_id, static_cast<std::uint8_t>(*cap), wallNow());
    res.detail = res.accepted ? "已送出 CAPABILITY_RESTORE" : "沒送出：機號不合法，或這個節點不在 cancel_authorities";
    RCLCPP_INFO(get_logger(), "能力恢復：agent %u 的 %s → %s", static_cast<unsigned>(req.agent_id), capabilityName(*cap),
      res.detail.c_str());
  }

  // 閘道：各台故障中的能力 = fleet.yaml 宣告的 − AGENT_STATE 的可用能力（還在線上的；2026-12-12）。有變化才發、印 log
  void publishCapabilityFaults(double now)
  {
    if (now - faults_checked_ < 1.0) {
      return;
    }
    faults_checked_ = now;
    const auto alive = comm_->aliveNeighbors(now);
    std::map<AgentId, Capabilities> faults;
    for (const auto & robot : registry_->robots) {
      if (std::find(alive.begin(), alive.end(), robot.id) == alive.end()) {
        continue;
      }
      const auto & ns = comm_->neighbors();
      const auto n = ns.find(robot.id);
      if (n == ns.end() || !n->second.has_status || n->second.gateway) {
        continue;
      }
      Capabilities declared = 0;
      for (const auto & name : robot.capabilities) {
        if (const auto c = capabilityFromName(name)) {
          declared |= capBit(*c);
        }
      }
      const Capabilities missing = declared & ~n->second.capabilities;
      if (missing != 0) {
        faults[robot.id] = missing;
      }
    }
    if (faults == last_faults_) {
      return;
    }
    for (const auto & [agent, caps] : faults) {
      const auto old = last_faults_.find(agent);
      const Capabilities fresh = caps & ~(old == last_faults_.end() ? 0 : old->second);
      if (fresh != 0) {
        RCLCPP_WARN(get_logger(), "值班：agent %u 的 %s 故障（E_HW）：需要它的任務不會派給這台；修好後呼叫 %s",
          static_cast<unsigned>(agent), capabilitiesToString(fresh).c_str(), restore_topic_.c_str());
      }
    }
    for (const auto & [agent, caps] : last_faults_) {
      const auto now_f = faults.find(agent);
      const Capabilities back = caps & ~(now_f == faults.end() ? 0 : now_f->second);
      if (back != 0) {
        RCLCPP_INFO(get_logger(), "值班：agent %u 的 %s 恢復", static_cast<unsigned>(agent), capabilitiesToString(back).c_str());
      }
    }
    last_faults_ = faults;
    std::string json = "{\"t\":" + std::to_string(now) + ",\"faults\":[";
    bool first = true;
    for (const auto & [agent, caps] : faults) {
      json += std::string(first ? "" : ",") + "{\"agent\":" + std::to_string(agent) + ",\"capabilities\":[";
      bool f2 = true;
      for (const auto & name : capabilityNames(caps)) {
        json += std::string(f2 ? "" : ",") + "\"" + name + "\"";
        f2 = false;
      }
      json += "]}";
      first = false;
    }
    json += "]}";
    std_msgs::msg::String m;
    m.data = json;
    faults_pub_->publish(m);
  }

  // 這台能做的動作（2026-11-20）：註冊表的動作 × 平台實作 × 可用能力（宣告的扣掉故障的）；變了才交給協定層、印 log
  void updateSupportedActions(double now)
  {
    if (!action_registry_) {
      return;
    }
    const std::set<std::string> next = swarm_cbba::supportedActions(*action_registry_, platform_name_,
        capabilityNames(availableCaps(state_)));
    if (next == supported_actions_ && comm_->supportedActions()) {
      return;
    }
    supported_actions_ = next;
    comm_->setSupportedActions(next, now);
    std::string list;
    for (const auto & a : next) {
      list += (list.empty() ? "" : "、") + a;
    }
    RCLCPP_INFO(get_logger(), "能做的動作（註冊表推導，%s）：%s", platform_name_.c_str(), list.empty() ? "（無）" : list.c_str());
  }

  // optional 角色的自動關閉（閘道，4e）：O1～O3 成立就送 TASK_CLOSE reason 4，log 原因、發 task_orphaned 一次給值班看
  //（原因 OPTIONAL_*，介面 v2.0）
  void dropOptionals(double now)
  {
    if (!gateway_) {
      return;
    }
    for (const DroppedOptional & d : gateway_->step(now)) {
      const auto it = comm_->agent().tasks().find(d.task);
      RCLCPP_WARN(get_logger(), "optional 角色 %s 略過（%s%s）：送 TASK_CLOSE reason 4，不會自動重開",
        taskName(d.task).c_str(), toString(d.reason),
        d.reason == OptionalDrop::GROUP_DONE ? "" : ("，" + std::to_string(static_cast<int>(d.waited)) + " s").c_str());
      if (it != comm_->agent().tasks().end()) {
        publishOrphan(it->second, orphanReasonOf(d.reason), d.reason == OptionalDrop::GROUP_DONE ? 0.0 : d.waited,
          std::string("optional 角色略過（") + toString(d.reason) + "）");
      }
    }
  }

  // 分配結果（閘道）：開著的任務的得標者與正式指派；內容變了才發，最快每 assignments_period 一次
  void publishAssignments(double now)
  {
    if (!assignments_pub_ || now - assignments_last_ < assignments_period_) {
      return;
    }
    AssignmentsMsg msg;
    msg.agent_id = agent_id_;
    const auto & agent = comm_->agent();
    for (const auto & [id, task] : agent.tasks()) {
      if (task.status != TaskStatus::OPEN) {
        continue;
      }
      swarm_interfaces::msg::TaskAssignment a;
      a.task_id = id;
      a.revision = task.revision;
      a.group_id = task.ext.group_id;
      a.role_index = task.ext.role_index;
      a.priority = priorityLevel(task);
      a.winner_id = agent.winner(id);
      a.winner_bid = a.winner_id != kNoAgent ? static_cast<float>(agent.score(id)) : 0.0f;
      const Assignment as = comm_->assignment(id);
      a.assign_version = as.version;
      a.assignee_id = as.assignee;
      a.assign_state = static_cast<std::uint8_t>(as.state);
      a.spec_ready = comm_->specReady(id);
      // 角色進度（L5＋L6 C 批）：原樣帶這份進度屬於哪一次指派、哪一個 revision，由使用的人判斷是否有效
      a.step_index = TaskProgressMsg::STEP_UNKNOWN;
      if (const ProgressRecord * p = comm_->progress(id)) {
        a.progress_assign_version = p->assign_version;
        a.progress_revision = p->task_revision;
        a.progress_executor = p->executor;
        a.phase = static_cast<std::uint8_t>(p->phase);
        a.step_index = p->step_index;
        a.milestones = milestoneNames(comm_->milestones(id, now));
      }
      // 最近一次正式指派的結束（TASK_RELEASE 或推定，2026-11-25）
      if (const auto rel = comm_->lastRelease(id)) {
        a.released_executor = rel->executor;
        a.released_assign_version = rel->version;
        a.release_reason = static_cast<std::uint8_t>(rel->reason);
        a.release_inferred = rel->inferred;
        a.release_stamp = toRosTime(rel->t);
      }
      if (gateway_) {
        if (const auto * known = gateway_->findTask(id)) {
          const TaskMeta & m = known->meta;
          a.incident_id = m.incident_id;
          a.source = static_cast<std::uint8_t>(m.source);
          a.event_type = m.event_type;
          a.event_type_id = m.event_type_id;
          a.task_type = m.task_type;
          a.task_type_id = m.task_type_id;
          a.role = m.role;
          a.role_id = m.role_id;
        }
      }
      msg.tasks.push_back(a);
    }
    if (assignments_sent_ && msg.tasks == last_assignments_.tasks) {
      return;
    }
    assignments_sent_ = true;
    assignments_last_ = now;
    last_assignments_ = msg;
    msg.stamp = toRosTime(now);
    assignments_pub_->publish(msg);
  }

  void publishPresence(double now)
  {
    if (!presence_pub_ || now - presence_last_ < presence_period_) {
      return;
    }
    presence_last_ = now;
    PresencesMsg msg;
    msg.stamp = toRosTime(now);
    msg.agent_id = agent_id_;
    for (const auto & [agent, n] : comm_->neighbors()) {
      if (!n.has_status || n.gateway) {
        continue;
      }
      swarm_interfaces::msg::AgentPresence p;
      p.agent_id = agent;
      p.participating = n.flags.participating;
      p.position.x = n.position.x;
      p.position.y = n.position.y;
      p.position.z = n.position.z;
      p.age_s = static_cast<float>(std::max(0.0, now - n.last_status));
      msg.agents.push_back(p);
    }
    presence_pub_->publish(msg);
  }

  void publishTx(double now)
  {
    if (tx_stats_sec_ <= 0.0 || now - tx_last_ < tx_stats_sec_) {
      return;
    }
    tx_last_ = now;
    const auto & st = comm_->stats();
    std_msgs::msg::UInt64MultiArray m;
    m.data = {st.tx_bytes, st.tx_retry_bytes, st.tx_relay_bytes};
    tx_pub_->publish(m);
  }

  // 封包統計（2026-10-28，協定版本 3）：每 stats_log_sec 印一次這段時間送出的流量與各種封包的則數、位元組，
  // 弱網測試比對補發的流量用（版本 2 的補發和已結束的任務數成正比）。0 = 不印
  void logStats(double now)
  {
    if (stats_log_sec_ <= 0.0) {
      return;
    }
    if (stats_last_ < 0.0) {
      stats_last_ = now;
      stats_prev_ = comm_->stats();
      return;
    }
    const double dt = now - stats_last_;
    if (dt < stats_log_sec_) {
      return;
    }
    const CommStats & st = comm_->stats();
    std::string detail;
    std::size_t bytes = 0;
    for (const auto & [type, count] : st.sent) {
      const auto prev = stats_prev_.sent.find(type);
      const auto prev_bytes = stats_prev_.sent_bytes.find(type);
      const int n = count - (prev != stats_prev_.sent.end() ? prev->second : 0);
      const std::size_t b = st.sent_bytes.at(type) -
        (prev_bytes != stats_prev_.sent_bytes.end() ? prev_bytes->second : 0);
      bytes += b;
      if (n > 0) {
        detail += std::string(detail.empty() ? "" : "、") + wire::toString(type) + " " + std::to_string(n) +
          " 則 " + std::to_string(b) + " B";
      }
    }
    RCLCPP_INFO(get_logger(),
      "封包統計 %.0f s：送出 %.2f kB/s（%s）；任務 %zu 個、補發佇列 %zu、缺口請求 %d、補發 %d 筆、收到補發 %d 筆、"
      "額度不足 %d 次", dt, bytes / dt / 1024.0, detail.c_str(), comm_->taskCount(), comm_->repairQueued(),
      st.gap_requests - stats_prev_.gap_requests, st.repair_items_sent - stats_prev_.repair_items_sent,
      st.repair_items_applied - stats_prev_.repair_items_applied, st.repair_deferred - stats_prev_.repair_deferred);
    stats_prev_ = st;
    stats_last_ = now;
  }

  // WAITING_SPEC 超過 spec_wait：告警（log＋task_spec_missing），之後每 spec_wait 再一次。補發由 CbbaComm 加強
  void checkSpecWait(double now)
  {
    const auto & w = assignments_->waitingSpec();
    if (!w || now - w->since < spec_wait_) {
      spec_warned_task_ = 0;
      return;
    }
    if (w->task == spec_warned_task_ && now - spec_warned_at_ < spec_wait_) {
      return;
    }
    spec_warned_task_ = w->task;
    spec_warned_at_ = now;
    const auto it = comm_->agent().tasks().find(w->task);
    if (it == comm_->agent().tasks().end()) {
      return;
    }
    RCLCPP_WARN(get_logger(), "任務 %s 排第一，但 TaskSpec（revision %u）等了 %.1f s 還沒收齊：向每個鄰居要，"
      "不發 current_task（不算失敗）", taskName(w->task).c_str(), static_cast<unsigned>(it->second.revision),
      now - w->since);
    spec_missing_pub_->publish(toMsg(it->second));
  }

  void publishOutputs(double now)
  {
    if (assignments_->takeAssignedChanged()) {
      TaskMsg msg;
      const auto & active = assignments_->active();
      if (active && comm_->agent().tasks().count(active->task) > 0) {
        const Task & t = comm_->agent().tasks().at(active->task);
        msg = toMsg(t);
        msg.assignment_version = active->version;   // 2026-11-19：執行端用來擋舊的指令（docs/execution_backend_plan.md）
        // TaskSpec（協定版本 4）：正式指派只在收齊後才建立（WAITING_SPEC），這裡一定有
        msg.spec = comm_->taskSpec(t.id).value_or(std::string());
        RCLCPP_INFO(get_logger(), "指派給 BT：%s (%.1f, %.1f, %.1f)", taskName(t.id).c_str(),
          t.position.x, t.position.y, t.position.z);
        warnSpecSchema(t.id, msg.spec);
        assignments_->setTaskTimeout(t.id, swarm_cbba::specTimeout(msg.spec).value_or(0.0));
      } else {
        msg.status = TaskMsg::CANCELLED;   // task_id = 0：沒有任務
        msg.status_stamp = toRosTime(now);
        RCLCPP_INFO(get_logger(), "指派給 BT：無");
      }
      current_pub_->publish(msg);
    }
    for (const AssignmentTiming & t : assignments_->takeTimings()) {
      const auto ms = [](double a, double b) {return a >= 0.0 && b >= 0.0 ? (b - a) * 1e3 : -1.0;};
      RCLCPP_INFO(get_logger(), "量測 %s：建立→排第一 %.0f ms、排第一→發布 %.0f ms（assign_hold）；建立→發布 %.0f ms",
        taskName(t.task).c_str(), ms(t.created, t.head), ms(t.head, t.assigned), ms(t.created, t.assigned));
    }
  }

  // 出價表（2026-10-20，使用者要每個任務每一台的出價當參考資料）：開著的任務第一次知道、得標者改變、
  // 這台的出價狀態（why）改變時印一行固定格式；docker/itest/bid_table.py 收集各台（無人機、狗）的 log 做成表格。
  // 只在這些時刻印，飛行中出價隨位置變動不印（會洗版）
  void logBids(double now)
  {
    const auto & agent = comm_->agent();
    for (const auto & [id, task] : agent.tasks()) {
      if (task.status != TaskStatus::OPEN) {
        continue;
      }
      const CbbaAgent::BidInfo b = agent.bidFor(id, now);
      const AgentId w = agent.winner(id);
      const auto key = std::make_pair(w, std::string(b.why));
      const auto it = bid_logged_.find(id);
      if (it != bid_logged_.end() && it->second == key) {
        continue;
      }
      bid_logged_[id] = key;
      RCLCPP_INFO(get_logger(), "出價表 task=%s type=%u x=%.1f y=%.1f agent=%u bid=%.3f why=%s winner=%u winner_bid=%.3f",
        taskName(id).c_str(), static_cast<unsigned>(task.type), task.position.x, task.position.y,
        static_cast<unsigned>(comm_->id()), b.bid, b.why,
        static_cast<unsigned>(w), agent.score(id));
    }
  }

  // log：路徑、任務結束、收斂、task_id 衝突
  void report(double now)
  {
    const auto & path = comm_->agent().path();
    if (path != last_path_) {
      std::string s;
      for (auto id : path) {
        s += (s.empty() ? "" : " → ") + taskName(id);
      }
      RCLCPP_INFO(get_logger(), "路徑：%s", s.empty() ? "（無）" : s.c_str());
      last_path_ = path;
      std_msgs::msg::UInt64MultiArray msg;
      msg.data.assign(path.begin(), path.end());
      path_pub_->publish(msg);
    }
    // 新知道的任務（自己建立、或收到別台的 TASK_ANNOUNCE）轉給 BT 一次
    if (announced_pub_) {
      for (const auto & [id, task] : comm_->agent().tasks()) {
        if (announced_.insert(id).second) {
          announced_pub_->publish(toMsg(task));
        }
      }
    }
    logBids(now);
    // 任務結束（自己收齊確認、或收到別台的 TASK_CLOSE）時印一次
    for (const auto & [id, task] : comm_->agent().tasks()) {
      if (task.status == TaskStatus::OPEN || !closed_.insert(id).second) {
        continue;
      }
      closed_pub_->publish(toMsg(task));
      const auto reason = comm_->closeReason(id);
      if (reason == wire::kCloseExpired) {
        RCLCPP_INFO(get_logger(), "任務 %s 已過期（建立者關閉，reason 3）", taskName(id).c_str());
        // 孤兒任務 EXPIRED 在這裡發（每個節點、每個任務剛好一次）：不在 takeExpired 發，因為建立者的 TASK_CLOSE
        // 常比本機的過期判定先到，那時 takeExpired 不會再有這個任務（2026-11-14 測試發現）
        publishOrphan(task, TaskOrphanedMsg::EXPIRED, 0.0, "expires 到了還沒完成");
      } else if (reason == wire::kCloseOptionalDropped) {
        RCLCPP_INFO(get_logger(), "任務 %s 已略過（optional 角色，reason 4）", taskName(id).c_str());
      } else if (task.status != TaskStatus::DONE) {
        RCLCPP_INFO(get_logger(), "任務 %s 已取消", taskName(id).c_str());
      } else if (const auto it = reported_at_.find(id); it != reported_at_.end()) {
        RCLCPP_INFO(get_logger(), "任務 %s 已確認完成（回報後 %.2f s）",
          taskName(id).c_str(), now - it->second);
      } else {
        RCLCPP_INFO(get_logger(), "任務 %s 已確認完成（收到完成證明）", taskName(id).c_str());
      }
    }

    checkOrphans(now);

    const bool converged = comm_->converged(now);
    if (converged && !last_converged_) {
      RCLCPP_INFO(get_logger(), "收斂：%zu 個任務，%zu 個鄰居", comm_->taskCount(),
        comm_->aliveNeighbors(now).size());
    }
    last_converged_ = converged;
    // 鄰居開始／停止參與出價時印一次
    for (const auto & [agent, n] : comm_->neighbors()) {
      if (!n.has_status) {
        continue;
      }
      const auto last = neighbor_participating_.find(agent);
      if (last == neighbor_participating_.end() || last->second != n.flags.participating) {
        neighbor_participating_[agent] = n.flags.participating;
        RCLCPP_INFO(get_logger(), "鄰居 %u：%s", agent, n.flags.participating ? "參與出價" : "不參與出價");
      }
    }
    // 鎖著、但持有者失聯的任務：先鎖著（原載具可能還在執行），到失聯接手的時限才撤銷、重新競標
    const auto lost = comm_->lockedByLostAgents(now);
    if (lost != last_lost_) {
      for (const auto & [task, holder] : lost) {
        if (std::find(last_lost_.begin(), last_lost_.end(), std::make_pair(task, holder)) == last_lost_.end()) {
          RCLCPP_WARN(get_logger(), "任務 %s 的持有者 agent %u 失聯：先鎖著，%.0f s 後沒恢復就重新競標",
            taskName(task).c_str(), holder, comm_->takeoverLimit(task));
        }
      }
      last_lost_ = lost;
    }
    // 閘道下達的能力恢復（CAPABILITY_RESTORE，2026-12-12）
    for (const std::uint8_t bit : comm_->takeCapabilityRestores()) {
      restoreLocalCapability(static_cast<Capability>(bit), "閘道下達");
    }
    if (gateway_ && registry_) {
      publishCapabilityFaults(now);
    }
    for (const TaskId task : comm_->takeExpired()) {
      RCLCPP_WARN(get_logger(), "任務 %s 過期（expires 到了）：這台不再出價%s", taskName(task).c_str(),
        taskCreator(task) == agent_id_ ? "，我是建立者，送 TASK_CLOSE（reason 3）" : "，等建立者關閉");
    }
    for (const auto & [task, holder] : comm_->takeTakeovers()) {
      RCLCPP_WARN(get_logger(), "失聯接手：任務 %s 的持有者 agent %u 失聯超過 %.0f s，撤銷、重新競標",
        taskName(task).c_str(), holder, comm_->takeoverLimit(task));
    }
    const auto & stats = comm_->stats();
    if (stats.task_conflicts != last_conflicts_) {
      last_conflicts_ = stats.task_conflicts;
      RCLCPP_ERROR(get_logger(),
        "task_id 衝突 %d 次：同一個 task_id 被宣布兩次，檢查各機的 agent_id 是否重複", last_conflicts_);
    }
    if (stats.rejected_closes != last_rejected_closes_) {
      last_rejected_closes_ = stats.rejected_closes;
      RCLCPP_WARN(get_logger(), "收到不合權限的 TASK_CLOSE 共 %d 次（舊版本的完成、沒有授權的取消），沒有套用",
        last_rejected_closes_);
    }
    if (stats.aborted_completions != last_aborted_) {
      last_aborted_ = stats.aborted_completions;
      RCLCPP_WARN(get_logger(), "完成宣告作廢 %d 次：別台知道更新的正式指派（這次是舊的回報）", last_aborted_);
    }
    if (stats.rejected_local_tasks != last_rejected_) {
      last_rejected_ = stats.rejected_local_tasks;
      RCLCPP_ERROR(get_logger(),
        "本機建立的任務有 %d 個和已知的 task_id 重複，沒有送出：BT 重開機後流水號要接續，不能重用",
        last_rejected_);
    }
    reportConflicts(now);
  }

  // 同機號衝突（協定版本 4）：log 錯誤、agent_conflict 發衝突的機號（自己的機號被別台用了也發自己的）
  void reportConflicts(double now)
  {
    for (const auto & [agent, c] : comm_->conflicts()) {
      if (conflict_reported_.insert({agent, c.rejected_session}).second) {
        RCLCPP_ERROR(get_logger(),
          "同機號衝突：機號 %u 有兩台在講話（session %016llX、%016llX）→ 留先出現的 %016llX，"
          "較晚那台的封包和它建立的任務都拒收。檢查各機的 agent_id", agent,
          static_cast<unsigned long long>(c.kept_session), static_cast<unsigned long long>(c.rejected_session),
          static_cast<unsigned long long>(c.kept_session));
        conflict_pub_->publish(std_msgs::msg::UInt16().set__data(agent));
      }
    }
    const auto self = comm_->selfConflict(now);
    if (self && conflict_reported_.insert({agent_id_, *self}).second) {
      RCLCPP_ERROR(get_logger(),
        "同機號衝突：另一台也用機號 %u（session %016llX，我是 %016llX）。先出現的那台會被留下，"
        "如果我比較晚，我建立的任務別台會拒收。檢查各機的 agent_id", agent_id_,
        static_cast<unsigned long long>(*self), static_cast<unsigned long long>(comm_->sessionId()));
      conflict_pub_->publish(std_msgs::msg::UInt16().set__data(agent_id_));
    }
  }

  int lock_fd_{-1};
  Epoch epoch_{0};
  std::set<std::pair<AgentId, std::uint64_t>> conflict_reported_;   // 已經報過的（機號, 被拒收的 session）
  rclcpp::Publisher<std_msgs::msg::UInt16>::SharedPtr conflict_pub_;
  AgentId agent_id_{50};
  std::string participate_{"state"};
  double state_timeout_{1.5};
  double recon_altitude_{5.0};
  double failure_exclude_sec_{60.0};
  double preempt_exclude_sec_{60.0};

  AgentState state_;
  std::unique_ptr<CbbaComm> comm_;
  std::unique_ptr<UdpLink> udp_;
  std::unique_ptr<AssignmentManager> assignments_;
  std::vector<std::pair<TaskId, AgentId>> last_lost_;
  bool have_state_{false};
  bool home_fixed_{false};       // home_position 有給：返航點不跟第一筆 robot_state
  double last_state_{0.0};
  std::uint8_t mode_{RobotStateMsg::AUTO};

  std::vector<TaskId> last_path_;
  double stats_log_sec_{10.0};   // 封包統計的間隔（0 = 不印）
  double tx_stats_sec_{0.2};     // cbba_tx 的間隔（0 = 不發）
  double tx_last_{-1e9};
  double stats_last_{-1.0};
  CommStats stats_prev_;
  std::map<TaskId, std::pair<AgentId, std::string>> bid_logged_;   // 出價表：上次印的（得標者, why）
  bool last_converged_{false};
  std::map<TaskId, double> reported_at_;   // 自己回報完成的時刻
  std::set<TaskId> closed_;                // 已經印過結束的任務
  std::set<TaskId> announced_;             // 已經發過 task_announced 的任務
  double orphan_warn_sec_{30.0};
  double orphan_no_capable_sec_{3.0};
  std::map<TaskId, double> unassigned_since_;   // 開著、沒有人得標的任務 → 從什麼時候開始
  std::map<TaskId, double> no_capable_since_;   // 開著、沒有人得標、全隊沒有能做的載具 → 從什麼時候開始
  std::set<TaskId> orphan_warned_;              // 已經警告過的孤兒任務（NO_WINNER）
  std::set<TaskId> no_capable_warned_;          // 已經報過 NO_CAPABLE 的任務
  int last_conflicts_{0};
  int last_rejected_{0};
  int last_rejected_closes_{0};
  int last_aborted_{0};
  std::map<AgentId, bool> neighbor_participating_;   // 上次印出的鄰居參與狀態

  rclcpp::Publisher<TaskMsg>::SharedPtr current_pub_;
  rclcpp::Publisher<TaskMsg>::SharedPtr closed_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt64MultiArray>::SharedPtr tx_pub_;
  rclcpp::Publisher<TaskMsg>::SharedPtr announced_pub_;   // 預設只有無人機（publish_announced）
  rclcpp::Publisher<TaskOrphanedMsg>::SharedPtr orphan_pub_;
  rclcpp::Publisher<TaskMsg>::SharedPtr spec_missing_pub_;
  // 閘道（participate: never）
  std::unique_ptr<Gateway> gateway_;
  std::optional<swarm_cbba::Registry> registry_;   // 閘道：語意名稱 → 編號（任務欄位補齊 02）、TaskSpec 檢查（10）
  std::optional<swarm_cbba::Site> site_;           // 閘道：TaskSpec 的位置、設備實例（site_dir）
  ApprovalQueue approvals_;                        // 閘道：核准（12）
  std::string approval_policy_{"none"};
  swarm_cbba::ValidateOptions spec_options_;   // 閘道：平台支援只警告（各台由註冊表推導能做的動作）
  // 這台能做的動作（2026-11-20）：由註冊表推導（updateSupportedActions）；沒有註冊表時不限制
  std::optional<swarm_cbba::Registry> action_registry_;
  std::string platform_name_;
  std::set<std::string> supported_actions_;
  std::string approvals_log_;
  rclcpp::Publisher<ApprovalStateMsg>::SharedPtr approvals_pub_;
  rclcpp::Service<ApproveTaskSrv>::SharedPtr approve_srv_;
  rclcpp::Publisher<TaskReportMsg>::SharedPtr reports_pub_;           // 閘道：結果（11）
  rclcpp::Publisher<IncidentEvidenceMsg>::SharedPtr evidence_pub_;    // 閘道：證據（03）
  std::string reports_log_;
  std::string evidence_log_;
  std::map<std::string, std::string> evidence_last_;                  // incident → 上次記的內容
  std::string gateway_state_file_;                 // 對照表存檔（任務欄位補齊 01）
  std::string gateway_state_saved_;                // 上次寫進檔案的內容（變了才寫）
  std::set<TaskId> schema_warned_;                 // 機器人：TaskSpec 的主版本不認得、已經警告過的任務
  std::array<int, 4> security_counts_{};          // 上次印的簽章擋下的數量
  double security_last_{-1.0};                     // 上次印的時刻
  std::map<TaskId, std::uint32_t> p0_fallback_version_;   // 單獨 P0 任務的 FallbackRequest 第幾次（冪等鍵）
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr zone_warning_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr capability_sub_;
  rclcpp::Service<InjectTaskSrv>::SharedPtr inject_srv_;
  rclcpp::Service<RestoreCapabilitySrv>::SharedPtr restore_srv_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr faults_pub_;
  std::map<AgentId, Capabilities> last_faults_;   // 上次發的各台故障能力
  std::string restore_topic_;
  double faults_checked_{-1e9};
  rclcpp::Publisher<AssignmentsMsg>::SharedPtr assignments_pub_;
  rclcpp::Publisher<PresencesMsg>::SharedPtr presence_pub_;
  double presence_period_{0.5};
  double presence_last_{-1e9};
  double assignments_period_{0.5};
  double assignments_last_{-1e9};
  bool assignments_sent_{false};
  AssignmentsMsg last_assignments_;
  double spec_wait_{5.0};
  double clock_skew_warn_{0.5};   // log 用（告警值）
  TaskId spec_warned_task_{0};
  double spec_warned_at_{-1e9};
  rclcpp::Publisher<std_msgs::msg::UInt64MultiArray>::SharedPtr path_pub_;
  rclcpp::Subscription<RobotStateMsg>::SharedPtr state_sub_;
  rclcpp::Subscription<TaskResultMsg>::SharedPtr result_sub_;
  rclcpp::Subscription<TaskMsg>::SharedPtr new_task_sub_;
  rclcpp::Subscription<DetectionMsg>::SharedPtr detection_sub_;
  // 角色協同（CB-4 第一批）
  rclcpp::Subscription<TaskProgressMsg>::SharedPtr progress_sub_;
  rclcpp::Publisher<TeammatesMsg>::SharedPtr teammates_pub_;
  struct SiblingSync
  {
    bool parsed{false};
    std::uint16_t revision{0};
    std::set<std::string> names;
  };
  struct GateCache
  {
    TaskId task{0};
    std::uint16_t revision{0};
    swarm_cbba::SpecGates gates;
    std::map<std::uint8_t, std::uint8_t> last_state;   // step → 上次的 gate 狀態（印變化）
    // 會合點（第二批）：第一個到的時刻（這台第一次看到）、已經印過逾時的步驟、同組其他角色的會合點名稱（task → (revision, 名稱)）
    std::map<std::uint8_t, double> sync_first;
    std::set<std::uint8_t> sync_timeout_logged;
    std::map<TaskId, SiblingSync> sibling_syncs;
  };
  std::optional<GateCache> gates_;
  // 第三批
  rclcpp::Subscription<IncidentUpdateMsg>::SharedPtr incident_sub_;
  rclcpp::Publisher<IncidentStateMsg>::SharedPtr incident_states_pub_;   // 閘道才有
  rclcpp::Publisher<FallbackRequestMsg>::SharedPtr fallback_pub_;        // 閘道才有
  std::string teammates_sig_;
  double next_teammates_{0.0};
  rclcpp::Publisher<DetectionMsg>::SharedPtr detections_pub_;   // 閘道才有
  bool gateway_online_{false};   // 機器人：上次印的閘道狀態（啟動時算斷線，聽到閘道時印「在線」）
  int last_evicted_{0};
  rclcpp::Subscription<TaskMsg>::SharedPtr cancel_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace cbba_core

namespace
{

// 當機時印呼叫堆疊（2026-10-28）：70% 掉包的弱網測試遇過一次 Segmentation fault，之後在 gdb 底下沒有重現
// （gdb 會改變時序）。改成節點自己處理：平常不做任何事、不影響時序；收到 SIGSEGV 等訊號時把堆疊寫到 stderr，
// 再照預設的方式結束（ros2 run 照樣印 Segmentation fault）。位址換成行號：
//   addr2line -f -C -e $(ros2 pkg prefix swarm_cbba)/lib/swarm_cbba/cbba_node <括號裡的 +0x 位移>
// （RelWithDebInfo 編譯才有行號；cbba_core 的函式在 libcbba_core_core 的那幾行，用那個 .so 換）
// 訊號處理裡只用 async-signal-safe 的函式：write、backtrace_symbols_fd（backtrace 在安裝時先呼叫一次，載入 libgcc）
void onCrash(int sig)
{
  static const char kHead[] = "\n===== cbba_node 當掉：收到訊號，呼叫堆疊如下 =====\n";
  if (write(STDERR_FILENO, kHead, sizeof(kHead) - 1) < 0) {}
  void * frames[64];
  const int n = backtrace(frames, 64);
  backtrace_symbols_fd(frames, n, STDERR_FILENO);
  static const char kTail[] = "===== 呼叫堆疊結束 =====\n";
  if (write(STDERR_FILENO, kTail, sizeof(kTail) - 1) < 0) {}
  std::signal(sig, SIG_DFL);
  std::raise(sig);
}

void installCrashHandler()
{
  void * warm[1];
  backtrace(warm, 1);
  // 堆疊溢位時原本的堆疊不能用：處理函式在另外一塊堆疊上跑
  static char alt_stack[64 * 1024];
  stack_t ss{};
  ss.ss_sp = alt_stack;
  ss.ss_size = sizeof(alt_stack);
  sigaltstack(&ss, nullptr);
  struct sigaction sa{};
  sa.sa_handler = onCrash;
  sigemptyset(&sa.sa_mask);
  sa.sa_flags = SA_ONSTACK | SA_RESETHAND;
  for (int sig : {SIGSEGV, SIGBUS, SIGFPE, SIGILL, SIGABRT}) {
    sigaction(sig, &sa, nullptr);
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  installCrashHandler();
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cbba_core::CbbaNode>());
  rclcpp::shutdown();
  return 0;
}
