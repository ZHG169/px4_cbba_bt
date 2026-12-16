// 單一載具的 CBBA 狀態與共識邏輯（不依賴 ROS，介面規格 v0.1）
//
// 每台載具只根據自己收到的訊息更新自己的表：
//   onTask()     收到 /swarm/tasks 的任務
//   onMessage()  收到 /swarm/cbba 的出價訊息（17 條消解規則 + 連鎖退標 + 重新出價）
//   reevaluate() 執行中依目前的位置、時間、電量重新計算手上任務的分數
//   makeMessage() 產生要廣播的訊息
//   setActive()  是否參與出價（例如還沒起飛時不參與）
//   releaseAgent() / releaseStale()  某台停止參與或失聯：把它得標的任務設為無人，重新出價
//   excludeTask() 自己做這個任務失敗：釋放並在一段時間內（或永久）不再對它出價（交回給其他載具）
//   countFailure() TRANSIENT 失敗的次數 f：成功率 p = 1/(1+f)，之後對它的出價打折（scoring.hpp），別台優先接手
//   setExecConstraints() 執行狀態的限制（2026-10-09）：已接受的任務釘在路徑最前面；
//                 搶占要「可以安全中斷、新任務優先級較高」；火警排隊最多 1 個、要在期限內做得完
//   setLocked()   別台已接受（保留／執行中）的任務：不出價（容量承諾）
//   suspendTask() BT 暫時拒絕：撤回出價，直到 resumeSuspended()（BT 的執行狀態改變時）
#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <vector>

#include "cbba_core/scoring.hpp"
#include "cbba_core/types.hpp"

namespace cbba_core
{

struct Bid
{
  TaskId task_id{0};
  double score{0.0};          // y
  AgentId winner{kNoAgent};   // z
};

struct CbbaMessage
{
  double stamp{0.0};          // 送出時間
  AgentId sender{kNoAgent};
  AgentType sender_type{AgentType::UAV};
  std::uint32_t seq{0};
  std::vector<Bid> bids;                 // 每個 OPEN 任務一筆
  std::map<AgentId, double> stamps;      // 傳送者最後一次取得各載具資訊的時間 (s)
};

// 執行狀態造成的限制，節點依 BT 的 ExecState 與已接受的指派設定
struct ExecConstraints
{
  bool accept_new{true};             // false：不加入新任務（BT 的執行狀態逾時、故障）
  std::vector<TaskId> pinned;        // 已接受的任務，依序釘在路徑最前面：[執行中, 保留]
  bool active_pinned{false};         // pinned[0] 是執行中的任務（不是只有保留）
  bool preemptible{true};            // 執行中的任務可以安全中斷
  double active_remaining{-1.0};     // 執行中任務的預估剩餘時間（秒）；負值 = 不知道（不知道時不能排隊）
  std::size_t max_queued_fires{1};   // 路徑上除了第一個之外，最多幾個火警（排隊）
  // false：不排在執行中任務的後面（插到最前面的搶占照常）。執行中的任務超過預估完成時間時（例如無人機懸停監控火點、
  // 等地面處置），實際還要多久不知道，排在後面的會一直等（2026-10-13 SITL 的 U6）
  bool queue_behind_active{true};
  double max_queue_wait{120.0};      // 沒有期限的任務最多等多久（秒，從任務建立時算）
};

enum class RuleAction { Leave, Update, Reset };

struct RuleInput
{
  AgentId me{kNoAgent};             // 接收者 i
  AgentId sender{kNoAgent};         // 傳送者 k
  AgentId sender_winner{kNoAgent};  // z_kj
  double sender_score{0.0};         // y_kj
  AgentId my_winner{kNoAgent};      // z_ij
  double my_score{0.0};             // y_ij
  const std::map<AgentId, double> * sender_stamps{nullptr};  // s_k
  const std::map<AgentId, double> * my_stamps{nullptr};      // s_i（更新前）
  double epsilon{1e-3};
};

struct RuleResult
{
  RuleAction action{RuleAction::Leave};
  int rule{0};  // 1~17，對應 Choi 2009 Table 1
};

// 消解規則表（純函數，供測試案例檔驗證）
RuleResult resolveConflict(const RuleInput & in);

class CbbaAgent
{
public:
  CbbaAgent(const AgentState & state, const ScoringParams & params);

  void setState(const AgentState & state) {state_ = state;}
  const AgentState & state() const {return state_;}
  const ScoringParams & params() const {return params_;}

  // 收到任務（新任務或狀態改變）。回傳 true 表示自己的表有改變，應立即廣播。
  bool onTask(const Task & task, double now);

  // 任務改版（協定版本 4 的 revision，2026-11-13，合約第三節）：進行中的任務換成新的內容（task.revision 要比已知的大）。
  // reauction = false（只改位置、時間、價值…）：得標者、得標價保留，手上有的照新內容重算（reevaluate；做不到就釋放）；
  // true（改了平台、能力、優先級）：得標者清掉、自己手上的釋放，重新出價。本機的成功率（失敗打折）保留。
  // rescore = false（任務欄位補齊 04，2026-11-17：只動了位置而且位移 < retarget_threshold）：只換內容，不重算、不釋放，
  // 得標者照舊（小幅移動不換人）。
  // 回傳 true 表示有改變（改版一定算，鄰居要盡快看到新的 revision）
  bool updateTask(const Task & task, bool reauction, double now, bool rescore = true);

  // 收到出價訊息。回傳 true 表示自己的表有改變，應立即廣播。
  bool onMessage(const CbbaMessage & msg, double now);

  // 依目前狀態重新計算手上任務的分數；電量不足時釋放任務。回傳 true 表示有改變。
  bool reevaluate(double now);

  // 自己完成了任務：標記為 DONE 並從 bundle 移除。回傳要在 /swarm/tasks 發布的任務。
  std::optional<Task> completeTask(TaskId id, double now);

  // 產生要廣播的訊息（seq 會遞增）
  CbbaMessage makeMessage(double now);

  // 超過 timeout 秒沒收到訊息的鄰居
  std::vector<AgentId> lostNeighbors(double now, double timeout) const;

  // 是否參與出價。停止時釋放自己所有的任務；恢復時重新出價。回傳 true 表示有改變。
  bool setActive(bool active, double now);
  bool active() const {return active_;}

  // 把 agent 得標的任務設為無人得標，再重新出價。回傳 true 表示有改變。
  bool releaseAgent(AgentId agent, double now);

  // 時間戳 s 超過 timeout 秒沒更新的載具視為失聯，釋放它得標的任務。
  // s 會經由鄰居的訊息傳遞，所以多跳之外、但仍有人聽得到的載具不會被誤判。
  bool releaseStale(double now, double timeout);

  // 自己做這個任務失敗：從 bundle 釋放（連同之後加入的），duration 秒內不再對它出價（kInf = 永久）。
  // 2026-10-12 起照 TaskResult.reason：PERMANENT 永久、其他（TRANSIENT／PREEMPTED／STOPPED）一段時間，
  // 時間到了在下一次 reevaluate（每 reevaluate_period）重新出價
  bool excludeTask(TaskId id, double now, double duration = kInf);
  bool excluded(TaskId id, double now) const;

  // TRANSIENT 失敗（2026-10-17）：失敗次數 + 1、Task::success_prob = 1/(1+f)。PERMANENT、PREEMPTED、STOPPED 不算
  // （不是「這台做不到這個點」）。max_failures > 0 且達到時永久排除。只在本機，不需要廣播。
  // 先 excludeTask（釋放）再呼叫：排除時間過後用新的成功率重新出價。回傳 true 表示有改變
  bool countFailure(TaskId id, double now);
  int failures(TaskId id) const;

  // 協同出價（任務欄位補齊 09，2026-11-18）：這個任務要等的前置角色里程碑、會合隊友的預估時刻（CbbaComm::updateCoopEta 算）。
  // 只在本機；值變了不馬上重算，下一次 reevaluate、出價時照新的值算。回傳 true 表示有改變
  bool setCoopEta(TaskId id, const CoopEta & eta);
  // 這台的執行端不支援這個任務的某個動作（2026-11-19，supported_actions）：只在本機；值變了不馬上重算。回傳 true 表示有改變
  bool setUnsupported(TaskId id, bool unsupported);

  // 執行狀態的限制。回傳 true 表示有改變（例如已接受的任務改了、不能再排隊的任務被釋放）
  bool setExecConstraints(const ExecConstraints & c, double now);
  const ExecConstraints & execConstraints() const {return exec_;}
  // 別台已接受（保留／執行中）的任務：不出價，自己手上有的釋放。回傳 true 表示有改變
  bool setLocked(const std::set<TaskId> & locked, double now);
  bool locked(TaskId id) const {return locked_.count(id) > 0;}
  // BT 暫時拒絕：釋放並暫停出價，直到 resumeSuspended()。回傳 true 表示有改變
  bool suspendTask(TaskId id, double now);
  bool resumeSuspended(double now);
  bool suspended(TaskId id) const {return suspended_.count(id) > 0;}
  // 排隊的硬性期限：有期限用期限；沒有期限用建立時刻 + max_queue_wait
  double queueDeadline(const Task & task) const;

  const std::map<AgentId, double> & stamps() const {return stamps_;}

  const std::vector<TaskId> & bundle() const {return bundle_;}  // 得標加入的順序
  const std::vector<TaskId> & path() const {return path_;}      // 實際執行的順序
  const std::map<TaskId, Task> & tasks() const {return tasks_;}
  AgentId winner(TaskId id) const;
  double score(TaskId id) const;

  // 這台現在對任務的出價（2026-10-20，出價表的 log 用；不影響分配）。why：
  //   in_bundle 已得標（bid = 得標時的出價）；bid 有出價但沒贏（和 buildBundle 同樣算法，受 bundle 上限）；
  //   platform 平台不符；capability 缺能力（2026-11-11）；infeasible 不能做（來不及、電量不夠）；
  //   excluded 失敗後排除中；locked 別台已接受；
  //   suspended BT 暫時拒絕；busy 不接新任務；inactive 不參與出價；closed 已結束；unknown 不認得
  struct BidInfo
  {
    double bid{0.0};
    const char * why{"unknown"};
  };
  BidInfo bidFor(TaskId id, double now) const;

private:
  bool isOpen(TaskId id) const;
  std::vector<Task> pathTasks(const std::vector<TaskId> & ids) const;
  bool releaseFrom(std::size_t bundle_index);
  bool releaseLost();
  bool releaseIf(const std::set<TaskId> & ids);
  bool buildBundle(double now);
  bool canPreempt(const Task & task) const;
  InsertionLimits limitsFor(const Task & task, const std::vector<TaskId> & path, double now) const;
  // distinct_agent_set（CB-4 第三批）：bundle 或已接受（pinned）的任務裡有同組另一個 distinct 角色 → 不能再接這個
  bool distinctConflict(const Task & task) const;
  // 團隊角色被搶占擠到後面時，照現在完整的路徑重算出價（只會降低；2026-12-16，itest group G22A）
  bool rebidDisplacedRoles(double now);

  AgentState state_;
  ScoringParams params_;

  std::map<TaskId, Task> tasks_;
  std::map<TaskId, double> y_;         // 已知的最高分
  std::map<TaskId, AgentId> z_;        // 已知的得標者
  std::map<AgentId, double> stamps_;   // s：最後一次取得各載具資訊的時間
  std::map<AgentId, double> last_heard_;
  std::map<AgentId, std::uint32_t> last_seq_;
  std::vector<TaskId> bundle_;
  std::vector<TaskId> path_;
  std::map<TaskId, double> excluded_;   // 任務 → 排除到什麼時刻（kInf = 永久）
  std::map<TaskId, int> fail_count_;    // 任務 → 這台 TRANSIENT 失敗的次數
  std::set<TaskId> suspended_;
  std::set<TaskId> locked_;
  ExecConstraints exec_;
  bool active_{true};
  std::uint32_t seq_{0};
};

}  // namespace cbba_core
