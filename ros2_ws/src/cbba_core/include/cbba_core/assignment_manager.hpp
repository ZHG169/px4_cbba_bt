// 正式指派的流程（不依賴 ROS，節點層把 BT 的訊息接進來）：2026-10-09
//
// CBBA 得標只是候選；BT（地面端）保有最終的接受與中斷權。流程：
//
//   路徑第一個任務連續 assign_hold 秒沒變
//     → 待接受：beginAssignment() 預先分配版本（這次請求的識別碼），送 ACTIVATE 請求給 BT。
//       舊的任務照常執行，assigned_task 不變（黑板不覆寫）
//     → BT 停止舊的、完成交接後回覆接受 → 版本變成「執行中」，發到 assigned_task
//     → 拒絕：結束這個版本；暫時（不可中斷階段等）→ 撤回出價，BT 的執行狀態改變時重新評估；
//             永久（能力、故障、不可達）→ 不再出價
//     → accept_timeout 內沒回覆：當成暫時拒絕，送 RELEASE 讓 BT 知道這個請求作廢；之後才到的接受回覆忽略
//
//   執行中任務之後的第一個火警（排隊）同樣經過接受，變成「保留」（RESERVE），全隊看得到、別台不出價。
//   執行中的任務結束、保留的任務排到第一時，先重新檢查可行性（核心的期限、電量），通過才變成「執行中」，
//   不再問一次 BT（它已經接受過保留）。
//
//   搶占：核心只在「可以安全中斷、新任務優先級較高」時，把新任務排到執行中任務的前面；
//   接受後，被中斷的任務結束這次指派（新版本），任務保留、重新開放競標，不送 TASK_CLOSE。
//
// require_accept = false（無人機的 BT 還沒好）：跳過和 BT 的握手（請求當下就算接受），
// 可行性檢查、版本、回報檢查照常。
//
// release（4f，2026-11-13）：排第一的任務有 release 時，等到「release − 前往時間」才建立正式指派、發 current_task
// （剛好在 release 時到達；之前不鎖定，別台照 CBBA 規則仍可以贏走）。
//
// 改版（2026-11-13）：執行中的任務只改了位置、時間、價值時指派保留，新 revision 的 TaskSpec 收齊後重發 current_task；
// 改了平台、能力、優先級時 CbbaComm 撤銷這台的指派，checkHeld 照「被更新的正式指派取代」處理。
//
// WAITING_SPEC（協定版本 4，2026-11-12，合約第二節「TaskSpec 的傳送」）：排第一、assign_hold 已過，但這個 revision 的
// TaskSpec 還沒收齊 → 不建立正式指派、不發 current_task（不鎖定，別台照 CBBA 規則仍可以贏走），等收齊立刻開始。
// 等超過 spec_wait 不算失敗：CbbaComm 改向每個鄰居要（setWaitingSpec 的 urgent），節點層告警（task_spec_missing）
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "cbba_core/cbba_comm.hpp"

namespace cbba_core
{

// BT 的執行狀態（swarm_interfaces/ExecState），fresh 由節點用本機收到的單調時間判斷
struct ExecInput
{
  bool fresh{false};
  std::uint8_t execution_state{0};
  bool preemptible{false};
  double remaining_time{-1.0};
  bool has_active{false};
  TaskId active_task{0};
  std::uint64_t active_version{0};
};
constexpr std::uint8_t kExecFault = 5;

struct AssignmentConfig
{
  bool require_accept{true};
  double assign_hold{0.6};        // 路徑第一個任務連續這麼久沒變才請 BT 接受
  double accept_timeout{3.0};     // 故障處理的上限，不是正常的反應時間
  std::size_t max_queued_fires{1};
  double max_queue_wait{120.0};
  // 執行中的任務超過「開始時估的前往＋停留時間」再加這麼多秒還沒完成：不再排隊接新任務（2026-10-13）
  double overrun_margin{10.0};
  double spec_wait{5.0};          // WAITING_SPEC 超過這麼久：加強補發、告警（不當成失敗）
  // all-or-nothing（CB-4 第二批，2026-11-16）：同組必要角色都有得標者、穩定 group_commit_hold 秒才各自提交（建立正式指派）；
  // 等超過 group_commit_timeout 通知一次（task_orphaned GROUP_INCOMPLETE），繼續等（取消或 fallback 由第三批的閘道決定）
  double group_commit_hold{1.0};
  double group_commit_timeout{30.0};
};

// WAITING_GROUP（CB-4 第二批）：all-or-nothing 的角色排第一，但同組必要角色還沒湊齊 → 像 WAITING_SPEC：
// 不建立正式指派、不鎖定、不發 current_task（暫定，別台照 CBBA 規則仍可以贏走）
struct WaitingGroup
{
  TaskId task{0};
  double since{0.0};
  std::optional<double> complete_since;   // 湊齊的時刻（要穩定 group_commit_hold）
  bool timeout_reported{false};
  std::vector<std::uint8_t> missing;
};
struct GroupTimeout
{
  TaskId task{0};
  double waited{0.0};
  std::vector<std::uint8_t> missing;
};

struct WaitingSpec
{
  TaskId task{0};
  double since{0.0};
};

enum class RequestKind : std::uint8_t { ACTIVATE = 1, RESERVE = 2, RELEASE = 3 };
enum class RejectReason : std::uint8_t { NONE = 0, TEMPORARY = 1, PERMANENT = 2 };

struct AssignmentRequest
{
  RequestKind kind{RequestKind::ACTIVATE};
  bool preempt{false};
  Task task;
  std::uint64_t version{0};
};

struct HeldAssignment
{
  TaskId task{0};
  std::uint64_t version{0};
};

// 分段量測（系統時鐘的秒；created 是建立者的時鐘，要對時）。running < 0 表示 BT 還沒回報在執行
struct AssignmentTiming
{
  TaskId task{0};
  std::uint64_t version{0};
  bool preempt{false};
  double created{0.0};    // 任務建立
  double head{0.0};       // 開始排在路徑第一（含 assign_hold 的等待）
  double request{0.0};    // 送出請求
  double accept{-1.0};    // BT 接受
  double assigned{-1.0};  // 發到 assigned_task
  double running{-1.0};   // BT 的 ExecState 回報在執行這個任務、這個版本
};

class AssignmentManager
{
public:
  // level：0 一般、1 警告、2 錯誤
  using Logger = std::function<void(int level, const std::string & text)>;

  AssignmentManager(CbbaComm & comm, const AssignmentConfig & config, Logger log);

  // 每個 tick 都給（BT 沒在回報時 fresh = false）
  void setExec(const ExecInput & exec, double now);
  // CB-4（2026-11-16）：BT 停在 wait_for 還沒滿足的 step（task_progress 的 phase BLOCKED）。保持正式指派，
  // 停住的時間不計入執行逾時（overrun：預估的完成時刻往後延）
  void setBlocked(TaskId task, bool blocked, double now);
  bool blocked() const {return blocked_since_.has_value();}
  // 任務層級的逾時（任務欄位補齊 10，2026-11-18；TaskSpec 的 timeout_s，節點層解析後給）：執行中超過這麼久
  //（停在 gate、會合點等的時間不算）→ takeTimedOut 回傳一次，節點當成 E_TIMEOUT 的失敗處理（釋放、TRANSIENT 排除）。
  // 0 = 不限。換任務時清掉
  void setTaskTimeout(TaskId task, double timeout_s);
  std::vector<TaskId> takeTimedOut();
  // 每個 tick（comm.poll 之後）：檢查持有的指派、逾時，決定要送的請求與 assigned_task
  void step(double now);
  // BT 的回覆：版本不是目前在等的那一個就忽略（延遲的接受不能啟動任務）
  void onResponse(TaskId task, std::uint64_t version, bool accepted, RejectReason reason,
    const std::string & detail, double now);
  // BT 的任務結果：要是目前執行中的任務、版本
  // 失敗時 exclude_sec 秒內不再對它出價（kInf = 永久；節點依 TaskResult.reason 決定）；
  // release_reason：TASK_RELEASE 的原因（節點依 TaskResult 決定，2026-11-25）
  ReportCheck onResult(TaskId task, std::uint64_t version, bool success, double now,
    double exclude_sec = kInf, ReleaseReason release_reason = ReleaseReason::EXECUTION_FAILED);

  std::vector<AssignmentRequest> takeRequests();
  bool takeAssignedChanged();   // assigned_task 要重發（內容是 active()）
  std::vector<AssignmentTiming> takeTimings();   // 量測完成的（BT 回報在執行；不用接受時是發布時）

  const std::optional<HeldAssignment> & active() const {return active_;}
  const std::optional<HeldAssignment> & reserved() const {return reserved_;}
  // 排第一、在等 TaskSpec 的任務（沒有時 nullopt）
  const std::optional<WaitingSpec> & waitingSpec() const {return waiting_spec_;}
  const std::optional<WaitingGroup> & waitingGroup() const {return waiting_group_;}
  // 上次呼叫之後等組湊齊超過 group_commit_timeout 的（每個任務一次，給節點發 task_orphaned）
  std::vector<GroupTimeout> takeGroupTimeouts();
  std::optional<HeldAssignment> pending() const;

private:
  struct Pending
  {
    RequestKind kind{RequestKind::ACTIVATE};
    bool preempt{false};
    TaskId task{0};
    std::uint64_t version{0};
    double sent{0.0};
  };

  void checkHeld(double now);
  void startRequest(RequestKind kind, TaskId task, bool preempt, double head_since, double now);
  void accept(const Pending & p, double now);
  void release(TaskId task, std::uint64_t version);
  void startActive(const HeldAssignment & a, double now);
  void abandonPending(const std::string & why);
  void updateConstraints(double now);
  bool updateCommitted();   // 回傳：執行中的任務是否已接近（commit_radius）
  double dispatchTime(TaskId task) const;   // 最早什麼時候發 current_task（release − 前往時間；沒有 release 時 −∞）
  void holdForRelease(TaskId task);
  TaskId release_hold_{0};
  bool inPath(TaskId task) const;
  std::string name(TaskId task, std::uint64_t version) const;
  void info(const std::string & text) {log_(0, text);}
  void warn(const std::string & text) {log_(1, text);}

  CbbaComm & comm_;
  AssignmentConfig config_;
  Logger log_;

  ExecInput exec_;
  std::tuple<bool, std::uint8_t, bool, bool, TaskId> exec_signature_{};

  std::optional<HeldAssignment> active_;
  std::optional<HeldAssignment> reserved_;
  std::optional<Pending> pending_;
  double active_since_{0.0};
  std::uint16_t active_revision_{0};
  bool committed_{false};       // 執行中的任務已接近（commit_radius 內），不可再被搶占
  TaskId committed_task_{0};   // 發給 BT 的 current_task 是哪個 revision（改版時重發）
  double active_expected_{0.0};    // 執行中任務預估的完成時刻（開始時估）
  bool overrun_{false};
  std::optional<double> blocked_since_;   // 執行中的任務停在 gate 的開始時刻
  TaskId blocked_task_{0};
  double blocked_total_{0.0};             // 這次執行停住的累計（任務層級逾時不算）
  TaskId timeout_task_{0};
  double timeout_s_{0.0};
  bool timeout_fired_{false};
  std::vector<TaskId> timed_out_;
  double last_mismatch_warn_{-1e9};

  TaskId candidate_{0};
  double candidate_since_{0.0};
  TaskId queue_candidate_{0};
  double queue_since_{0.0};
  std::optional<WaitingSpec> waiting_spec_;
  void setWaiting(TaskId task, double now);
  // all-or-nothing：這個任務可以提交了嗎（不是 all-or-nothing 的一律可以）；不行時記在 waiting_group_
  bool groupReady(TaskId task, double now);
  void clearWaitingGroup(TaskId keep);
  std::optional<WaitingGroup> waiting_group_;
  std::vector<GroupTimeout> group_timeouts_;

  std::vector<AssignmentRequest> requests_;
  bool assigned_changed_{true};   // 一開始發一次「沒有任務」
  std::map<std::pair<TaskId, std::uint64_t>, AssignmentTiming> timings_;
  std::vector<AssignmentTiming> finished_timings_;
};

}  // namespace cbba_core
