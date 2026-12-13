// 無人機 BT 的葉節點：TaskSpec 的 steps 一步一步交給 uav_adapter（2026-11-26，2-1b M1 第二步，docs/uav_adapter_plan.md 第 3 節）
//
// 架構 A：uav_adapter 是唯一控制 PX4 的程式（起飛、避碰、待命、返航、降落），BT 只決定「這一步做什麼」。
// 骨架（伯宇的 task_manager：哨兵、佇列、LoopWaypoint／LoopTask、ReportTaskResult）不動，只換葉節點：
//   一個外部點 = 一個任務；它的 tasks = spec 的 steps（每一步一個 Task，action 照 2-1b 的名稱）＋ report_result。
//   ExecuteStep        通用的 Action client：先看這一步的 gate（teammates），開了才送 /<ns>/execute_step，等結果；
//                      被哨兵 halt 時取消 goal（照狗的 GoTo 對 Nav2 的寫法）。順便回報 task_progress（BT 直接發，和狗一樣）
//                      track：鎖定期間回報目標；同組的後一棒看到目標就交接（取消 goal、這一步成功），duration_s 只是上限
//   HandleStepFailure  一步失敗 = 整個任務失敗：帶著 adapter 的失敗碼交還 CBBA（task_result），不做後面的步驟
// ROS 的部分（Action client、teammates、task_progress）在 node 層，經 StepPort 注入；這裡不依賴 ROS 的通訊，可以用假的 port 測
// （log 照骨架用 say()，所以和 skeleton/*.hpp 一樣寫在標頭裡，編進 node 與測試）。
//
// 和舊的（NavigateTo／AirRecon）不同：只執行新型任務（current_task.spec 有 steps）；看到火只由 adapter 發 Detection，
// 不建地面任務、不懸停監控（盯火改由 fire_response 範本的 aerial_overwatch 角色派給無人機）。
#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <optional>
#include <string>
#include <vector>

#include <behaviortree_cpp/bt_factory.h>
#include <yaml-cpp/yaml.h>

#include "uav_px4_bt/skeleton/bt_nodes.hpp"

namespace uav_px4_bt
{

// ===== node 層提供的介面 =====

struct StepRequest
{
  std::uint64_t task_id{0};      // 0 = 不是 CBBA 任務（人工指派、急停懸停）
  std::uint16_t revision{0};
  std::uint32_t step_index{0};
  std::string action;
  std::string object;
  std::string location_json;     // 空 = 沒有
  std::string params_json;       // 空 = 全部預設
};

// ExecuteStep.action 的 Result（status 同 Result 的常數：0 成功、1 失敗、2 取消、3 逾時）
struct StepReply
{
  std::uint8_t status{0};
  std::string failure_code;
  std::string detail;
  std::string findings_json{"[]"};
};

// ExecuteStep.action 的 feedback 裡 track 正在跟的目標（2.17.0，2026-12-02 M3；adapter 看得到才有）
struct StepTarget
{
  double x{0.0};
  double y{0.0};
  std::uint32_t track_id{0};
  bool locked{false};
};

// track 鎖定期間多遠才再送一次 incident_update（目標移動；同一個位置不重送，免得閘道一直改版）、最短間隔
constexpr double kLocalizeMoveM = 3.0;
constexpr double kLocalizeMinPeriodS = 1.0;

enum class GateState : std::uint8_t { OPEN = 0, WAITING = 1, UNSATISFIABLE = 2 };   // 同 StepGate.msg

// TaskProgress.msg 的 PHASE_*
namespace phase
{
constexpr std::uint8_t EN_ROUTE = 2, ARRIVED = 3, EXECUTING = 4, BLOCKED = 5, ARRIVED_WAITING = 6;
}

class StepPort
{
public:
  virtual ~StepPort() = default;
  // 送一個 goal；回傳這次的編號（poll、cancel 用），0 = 送不出去（adapter 不在）
  virtual std::uint64_t send(const StepRequest & req) = 0;
  // 取消（結果不會再交給 poll）
  virtual void cancel(std::uint64_t token) = 0;
  // 結果到了就回傳（拿一次）
  virtual std::optional<StepReply> poll(std::uint64_t token) = 0;
  // 這個任務第 step 步的 gate（teammates）。sync = 這一步是會合點；waiting = 還沒滿足的條件（log 用）
  virtual GateState gate(std::uint64_t task_id, std::uint32_t step, bool & sync, std::string & waiting) = 0;
  // task_progress（milestone 空 = 只更新階段）
  virtual void progress(std::uint64_t task_id, std::uint8_t phase, std::uint32_t step, const std::string & milestone) = 0;
  // 宣告「已定位目標」（incident_update，declares_localized）：track 鎖定後送目標位置；閘道驗證通過才在新的 incident
  // revision 記 target_localized（入侵範本的前後包夾等它，2026-11-28）。2026-12-02（M3）：鎖定期間目標移動 kLocalizeMoveM 也送
  // （事件位置改版，後一棒的目標跟著換）。預設不做事
  virtual void localize(std::uint64_t /*task_id*/, double /*x*/, double /*y*/, std::uint32_t /*track_id*/ = 0) {}
  // 這個 goal 最近一次 feedback 裡 track 正在跟的目標（沒有 → nullopt）。預設沒有
  virtual std::optional<StepTarget> target(std::uint64_t /*token*/) {return std::nullopt;}
  // 追蹤交接（2026-12-02，M3 第 3 項；2-1b「前者確認後者已鎖定才釋放」）：在等我的角色（後一棒：precedence 或 wait_for 指到我）
  // 都已經鎖定目標（handoverReady）。成立一次就記住到換任務（目標改版時事件結果型的里程碑會被清掉，不能因此又不交接）。
  // 不是角色組 → false。預設 false
  virtual bool handedOver(std::uint64_t /*task_id*/) {return false;}
};

// ===== 追蹤交接的條件（2026-12-13，使用者定：「全部」＋「不等＋底線」） =====

// 一個在等我的角色（後一棒）的狀況，從 teammates 換算
struct HandoverRole
{
  bool done{false};        // 已完成（算已鎖定）
  bool active{false};      // 有正式指派、還在做（OPEN、取消、略過、過期 = false：沒有執行者，不等）
  bool lost{false};        // 執行者失聯（不等）
  bool locked{false};      // 目前的執行者回報 target_locked 或 has_observation（換人時 cbba_node 清掉舊執行者的里程碑）
};

// 交接（結束 track）的條件：
//   全部：目前還有執行者、連得上的後一棒，都已鎖定（或已完成）
//   不等：沒有執行者（還沒人接、換人中、被取消）或執行者失聯的角色不算——不為它們把無人機綁住，30 s 的 duration_s 上限照舊
//   底線：至少一個後一棒已鎖定（或已完成）——後一棒都失聯、換人中時，不放手（跟到上限），目標不會沒人看著
// 2026-12-02～12-13 的舊規則是「任一個看到就交接」：front、rear 兩隻狗，rear 看到時 front 還沒（晚 5 s），無人機就先走了
inline bool handoverReady(const std::vector<HandoverRole> & roles)
{
  int locked = 0;
  for (const HandoverRole & r : roles) {
    if (r.done) {
      ++locked;
      continue;
    }
    if (!r.active || r.lost) {
      continue;
    }
    if (!r.locked) {
      return false;
    }
    ++locked;
  }
  return locked > 0;
}

// ===== spec → 外部點 =====

// YAML 節點（從 JSON 讀進來的）→ JSON 字串：數字、true／false、null 原樣，其他加引號
inline std::string toJson(const YAML::Node & n);

// 外部點：spec 的 steps[from_step..] 各一個 Task（參數 task_id、revision、step_index、object、location_json、params_json），
// 最後 report_result。go_to、inspect 沒寫 location 時用任務的位置（current_task.position）。
// spec 讀不了、沒有 steps、某一步沒有 action → nullopt，err 寫原因
inline std::optional<task_manager::Waypoint> makeSpecWaypoint(const char * prefix, std::uint64_t task_id, std::uint16_t revision,
  const std::string & spec, std::size_t from_step, double x, double y, double z, std::string & err);

// 人工指派（平板）：go_to (x, y) → wait duration_sec（0 = 不等）→ report_result
inline task_manager::Waypoint makeManualWaypoint(std::uint64_t id, double x, double y, double duration_sec);

// 例行巡邏的點（2026-11-26）：go_to → inspect dwell_s 秒（task_id 0，不回報、不發進度）；id 是點的名稱（不是 cbba_／manual_）
struct PatrolPoint
{
  std::string name;
  double x{0.0};
  double y{0.0};
};
inline task_manager::Waypoint makePatrolWaypoint(const PatrolPoint & p, double dwell_s, double altitude_m);

// 巡邏點預約（2026-11-27，D7：兩台同時停在 G2）：別台的預約（機號, 點的編號 patrolPointId）
struct OtherReservation
{
  std::uint16_t agent{0};
  std::uint16_t point{0};
};
// 從 from 起依序找第一個沒被別台預約的點；全部被預約 → nullopt（在固定位置等，不去追同一個點）
inline std::optional<std::size_t> pickPatrolPoint(const std::vector<std::uint16_t> & ids, std::size_t from,
  const std::vector<OtherReservation> & others)
{
  for (std::size_t k = 0; k < ids.size(); ++k) {
    const std::size_t i = (from + k) % ids.size();
    if (std::none_of(others.begin(), others.end(), [&](const OtherReservation & o) {return o.point == ids[i];})) {
      return i;
    }
  }
  return std::nullopt;
}
// 兩台同時預約了同一個點（幾乎同時選到）：機號大的讓
inline bool patrolConflict(std::uint16_t id, std::uint16_t self, const std::vector<OtherReservation> & others)
{
  return std::any_of(others.begin(), others.end(), [&](const OtherReservation & o) {return o.point == id && o.agent < self;});
}

// task_result 的 detail 開頭是失敗碼（E_*）時拆出來；沒有時回傳空字串
inline std::string failureCodeOf(const std::string & detail);

// ===== 葉節點 =====

// track 的回報狀態：同一個任務改版時（監視器看到目標移動 → BT 重送這一步），新的 ExecuteStep 沿用上一個的，
// 不會一開始就重報 target_locked、重送 incident_update（2026-12-02，M3 第 4 項）。只記最後一個任務。
// 放在 ExecuteStep 外面：巢狀類別有預設成員初值時，外層類別結束前不能用它當 static 成員的型別
struct TrackMemo
{
  std::uint64_t task_id{0};
  std::uint32_t step{0};
  bool locked_sent{false};
  bool localized{false};
  double x{0.0};
  double y{0.0};
  std::chrono::steady_clock::time_point t{};
};

class ExecuteStep : public BT::StatefulActionNode
{
public:
  ExecuteStep(const std::string & name, const BT::NodeConfig & config) : StatefulActionNode(name, config) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<task_manager::Task>("task")};   // StepPort 從 blackboard 的 "step_port" 拿（同 uav_ctx 的做法）
  }
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  BT::NodeStatus fail(const std::string & code, const std::string & detail);

  StepPort * port_{nullptr};
  StepRequest req_;
  bool cbba_{false};             // CBBA 的點才看 gate、回報進度
  std::string wp_;
  enum class Stage { GATE, SENT, DONE } stage_{Stage::DONE};
  std::uint64_t token_{0};
  int shown_{-1};                // 已回報的等待階段（BLOCKED／ARRIVED_WAITING），-1 = 沒有
  // track（2026-12-02，M3）：鎖定時回報 target_locked 一次；之後目標移動 kLocalizeMoveM 才再送 incident_update
  void watchTarget();
  // track 結束（adapter 回成功，或交接時 BT 自己結束）：補 target_locked、報 has_observation、目標又動了 kLocalizeMoveM 才再定位一次。
  // claim = false：沒跟上過目標（交接時後一棒早就看到了，例如無人機還在「分不出」），里程碑和定位都不報（2026-12-03）
  void trackDone(const std::optional<StepTarget> & last, bool claim = true);
  // 同一個任務改版時沿用的回報狀態（TrackMemo）。類別成員，不用函式內的 static：GCC 13 對它報 -Wdangling-pointer 誤報
  static inline TrackMemo memo_;
  void saveMemo();
  bool locked_sent_{false};
  bool localized_{false};
  double loc_x_{0.0};
  double loc_y_{0.0};
  std::chrono::steady_clock::time_point loc_t_{};
};

class HandleStepFailure : public BT::SyncActionNode
{
public:
  HandleStepFailure(const std::string & name, const BT::NodeConfig & config) : SyncActionNode(name, config) {}
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<task_manager::Waypoint>("waypoint"), BT::OutputPort<std::uint64_t>("current"),
      BT::OutputPort<std::uint64_t>("active")};
  }
  BT::NodeStatus tick() override;
};

inline void registerStepLeaves(BT::BehaviorTreeFactory & factory);

// ===========================================================================
// 實作
// ===========================================================================

inline std::string jsonQuote(const std::string & v)
{
  std::string o = "\"";
  for (const char c : v) {
    switch (c) {
      case '"': o += "\\\""; break;
      case '\\': o += "\\\\"; break;
      case '\n': o += "\\n"; break;
      case '\t': o += "\\t"; break;
      default: o += c; break;
    }
  }
  return o + "\"";
}

inline std::string toJson(const YAML::Node & n)
{
  if (!n || n.IsNull()) {
    return "null";
  }
  if (n.IsSequence()) {
    std::string o = "[";
    for (std::size_t i = 0; i < n.size(); ++i) {
      o += (i ? "," : "") + toJson(n[i]);
    }
    return o + "]";
  }
  if (n.IsMap()) {
    std::string o = "{";
    bool first = true;
    for (const auto & kv : n) {
      o += (first ? "" : ",") + jsonQuote(kv.first.Scalar()) + ":" + toJson(kv.second);
      first = false;
    }
    return o + "}";
  }
  const std::string v = n.Scalar();
  // JSON 裡原本加引號的字串（Tag "!"）照字串；沒加引號的數字、true／false 原樣
  if (n.Tag() != "!") {
    if (v == "true" || v == "false" || v == "null") {
      return v;
    }
    char * end = nullptr;
    std::strtod(v.c_str(), &end);
    if (!v.empty() && *end == '\0') {
      return v;
    }
  }
  return jsonQuote(v);
}

inline std::optional<task_manager::Waypoint> makeSpecWaypoint(const char * prefix, std::uint64_t task_id,
  std::uint16_t revision, const std::string & spec, std::size_t from_step, double x, double y, double z, std::string & err)
{
  YAML::Node root;
  try {
    root = YAML::Load(spec);
  } catch (const YAML::Exception & e) {
    err = std::string("spec 讀不了：") + e.what();
    return std::nullopt;
  }
  const YAML::Node steps = root.IsMap() ? root["steps"] : YAML::Node();
  if (!steps || !steps.IsSequence() || steps.size() == 0) {
    err = "spec 沒有 steps（無人機只執行新型任務）";
    return std::nullopt;
  }
  task_manager::Waypoint w;
  w.id = prefix + std::to_string(task_id);
  w.x = x;
  w.y = y;
  w.on_nav_fail = "skip_waypoint";
  const std::string here = "{\"x\":" + std::to_string(x) + ",\"y\":" + std::to_string(y) + ",\"z\":" + std::to_string(z) + "}";
  for (std::size_t i = std::min(from_step, steps.size() - 1); i < steps.size(); ++i) {
    const YAML::Node s = steps[i];
    const YAML::Node a = s.IsMap() ? s["action"] : YAML::Node();
    if (!a || !a.IsScalar() || a.Scalar().empty()) {
      err = "spec 的第 " + std::to_string(i) + " 步沒有 action";
      return std::nullopt;
    }
    task_manager::Task t;
    t.action = a.Scalar();
    t.params["task_id"] = std::to_string(task_id);
    t.params["revision"] = std::to_string(revision);
    t.params["step_index"] = std::to_string(i);
    if (s["object"] && s["object"].IsScalar()) {
      t.params["object"] = s["object"].Scalar();
    }
    if (s["location"] && s["location"].IsMap()) {
      t.params["location_json"] = toJson(s["location"]);
    } else if (t.action == "go_to" || t.action == "inspect") {
      t.params["location_json"] = here;   // 沒寫 location：任務的位置（同狗的 BT）
    }
    if (s["params"] && s["params"].IsMap()) {
      t.params["params_json"] = toJson(s["params"]);
    }
    w.tasks.push_back(t);
  }
  task_manager::Task rep;
  rep.action = "report_result";
  rep.params = {{"task_id", std::to_string(task_id)}};
  w.tasks.push_back(rep);
  return w;
}

inline task_manager::Waypoint makeManualWaypoint(std::uint64_t id, double x, double y, double duration_sec)
{
  task_manager::Waypoint w;
  w.id = "manual_" + std::to_string(id);
  w.x = x;
  w.y = y;
  w.on_nav_fail = "skip_waypoint";
  task_manager::Task go;
  go.action = "go_to";
  go.params = {{"task_id", "0"}, {"step_index", "0"},
    {"location_json", "{\"x\":" + std::to_string(x) + ",\"y\":" + std::to_string(y) + "}"}};
  w.tasks.push_back(go);
  if (duration_sec > 0.0) {
    task_manager::Task wait;
    wait.action = "wait";
    wait.params = {{"task_id", "0"}, {"step_index", "1"}, {"params_json", "{\"duration_s\":" + std::to_string(duration_sec) + "}"}};
    w.tasks.push_back(wait);
  }
  task_manager::Task rep;
  rep.action = "report_result";
  rep.params = {{"task_id", std::to_string(id)}};
  w.tasks.push_back(rep);
  return w;
}

inline task_manager::Waypoint makePatrolWaypoint(const PatrolPoint & p, double dwell_s, double altitude_m)
{
  task_manager::Waypoint w;
  w.id = p.name;
  w.x = p.x;
  w.y = p.y;
  w.on_nav_fail = "skip_waypoint";
  const std::string alt = altitude_m > 0.0 ? ",\"altitude_m\":" + std::to_string(altitude_m) : "";
  task_manager::Task go;
  go.action = "go_to";
  go.params = {{"task_id", "0"}, {"step_index", "0"},
    {"location_json", "{\"x\":" + std::to_string(p.x) + ",\"y\":" + std::to_string(p.y) + "}"}};
  if (!alt.empty()) {
    go.params["params_json"] = "{" + alt.substr(1) + "}";
  }
  w.tasks.push_back(go);
  if (dwell_s > 0.0) {
    task_manager::Task look;
    look.action = "inspect";
    look.params = {{"task_id", "0"}, {"step_index", "1"},
      {"params_json", "{\"duration_s\":" + std::to_string(dwell_s) + alt + "}"}};
    w.tasks.push_back(look);
  }
  return w;
}

inline std::string failureCodeOf(const std::string & detail)
{
  if (detail.rfind("E_", 0) != 0) {
    return "";
  }
  const auto end = detail.find_first_not_of("ABCDEFGHIJKLMNOPQRSTUVWXYZ_");
  return detail.substr(0, end);
}

inline BT::NodeStatus ExecuteStep::fail(const std::string & code, const std::string & detail)
{
  stage_ = Stage::DONE;
  task_manager::g_ctx.last_error = code + " " + detail;
  task_manager::g_ctx.results.push_back({wp_, req_.action, "FAILED", task_manager::g_ctx.last_error});
  task_manager::say("ExecuteStep", "✗ 第 " + std::to_string(req_.step_index) + " 步 " + req_.action + " 失敗：" +
    task_manager::g_ctx.last_error);
  return BT::NodeStatus::FAILURE;
}

inline BT::NodeStatus ExecuteStep::onStart()
{
  const auto in = getInput<task_manager::Task>("task");
  if (!in) {
    return fail("E_PRECONDITION", "沒有 task");
  }
  const task_manager::Task & t = in.value();
  try {
    port_ = config().blackboard->get<StepPort *>("step_port");
  } catch (...) {
    port_ = nullptr;
  }
  wp_ = task_manager::g_ctx.current_waypoint;
  req_ = StepRequest{};
  req_.task_id = std::strtoull(t.get("task_id", "0").c_str(), nullptr, 10);
  req_.revision = static_cast<std::uint16_t>(std::strtoul(t.get("revision", "0").c_str(), nullptr, 10));
  req_.step_index = static_cast<std::uint32_t>(std::strtoul(t.get("step_index", "0").c_str(), nullptr, 10));
  req_.action = t.action;
  req_.object = t.get("object");
  req_.location_json = t.get("location_json");
  req_.params_json = t.get("params_json");
  if (!port_) {
    return fail("E_COMM", "沒有 step_port（node 層沒接上）");
  }
  cbba_ = task_manager::hasPrefix(wp_, "cbba_") && req_.task_id != 0;
  stage_ = Stage::GATE;
  shown_ = -1;
  token_ = 0;
  return onRunning();
}

inline BT::NodeStatus ExecuteStep::onRunning()
{
  const bool walk = req_.action == "go_to";
  const std::string name = "第 " + std::to_string(req_.step_index) + " 步 " + req_.action;
  if (stage_ == Stage::GATE) {
    if (cbba_) {
      bool sync = false;
      std::string waiting;
      const GateState g = port_->gate(req_.task_id, req_.step_index, sync, waiting);
      if (g != GateState::OPEN) {
        // 停住（保持指派、不計逾時）：會合點 = 到了在等同伴，其他 = 前置條件還沒滿足
        const int ph = sync ? phase::ARRIVED_WAITING : phase::BLOCKED;
        if (ph != shown_) {
          shown_ = ph;
          port_->progress(req_.task_id, static_cast<std::uint8_t>(ph), req_.step_index, "");
          task_manager::say("ExecuteStep", "⏸ " + name + (sync ? " 到會合點，等同伴" : " 等前置條件") +
            (waiting.empty() ? "" : "：" + waiting) + (g == GateState::UNSATISFIABLE ? "（不會滿足，等閘道處理）" : ""));
        }
        return BT::NodeStatus::RUNNING;
      }
    }
    token_ = port_->send(req_);
    if (token_ == 0) {
      return fail("E_COMM", "uav_adapter 不在（execute_step 沒有 server）");
    }
    stage_ = Stage::SENT;
    locked_sent_ = false;
    localized_ = false;
    if (req_.action == "track" && memo_.task_id == req_.task_id && memo_.step == req_.step_index) {
      locked_sent_ = memo_.locked_sent;   // 同一個 track 改版重送：沿用
      localized_ = memo_.localized;
      loc_x_ = memo_.x;
      loc_y_ = memo_.y;
      loc_t_ = memo_.t;
    }
    if (cbba_) {
      port_->progress(req_.task_id, walk ? phase::EN_ROUTE : phase::EXECUTING, req_.step_index, walk ? "" : "started");
    }
    task_manager::say("ExecuteStep", "▶ " + name + (req_.location_json.empty() ? "" : "  " + req_.location_json));
    return BT::NodeStatus::RUNNING;
  }
  if (stage_ != Stage::SENT) {
    return BT::NodeStatus::FAILURE;
  }
  const auto r = port_->poll(token_);
  if (!r) {
    if (cbba_ && req_.action == "track") {
      watchTarget();
      // 追蹤交接：後一棒已經看到目標 → 取消 adapter 的 goal、這一步成功（duration_s 只是上限：後一棒一直沒到時照樣結束）
      if (port_->handedOver(req_.task_id)) {
        const auto last = port_->target(token_);   // cancel 之後就拿不到了
        const bool claim = locked_sent_ || (last && last->locked);
        port_->cancel(token_);
        stage_ = Stage::DONE;
        task_manager::g_ctx.results.push_back({wp_, req_.action, "OK", claim ? "交接" : "交接（沒跟上目標）"});
        trackDone(last, claim);
        task_manager::say("ExecuteStep", "✓ " + name + "：同組的後一棒已看到目標 → 交接、結束追蹤" +
          (claim ? "" : "（自己還沒跟上，不報 target_locked、has_observation）"));
        return BT::NodeStatus::SUCCESS;
      }
    }
    return BT::NodeStatus::RUNNING;
  }
  if (r->status == 0) {
    stage_ = Stage::DONE;
    task_manager::g_ctx.results.push_back({wp_, req_.action, "OK", r->detail});
    if (cbba_ && walk) {
      port_->progress(req_.task_id, phase::ARRIVED, req_.step_index, "arrived");
    } else if (cbba_ && req_.action == "inspect") {
      port_->progress(req_.task_id, phase::EXECUTING, req_.step_index, "has_observation");
    } else if (cbba_ && req_.action == "track") {   // actions.yaml 的 effects：target_locked、has_observation
      std::optional<StepTarget> last;
      try {   // findings 的目標位置 → 宣告已定位（adapter 的 track 結果：{"kind":"track", …, "x", "y"}）
        const YAML::Node f = YAML::Load(r->findings_json);
        for (std::size_t i = 0; f.IsSequence() && i < f.size(); ++i) {
          if (f[i]["kind"] && f[i]["kind"].as<std::string>() == "track" && f[i]["x"] && f[i]["y"]) {
            last = StepTarget{f[i]["x"].as<double>(), f[i]["y"].as<double>(),
              f[i]["onboard_track_id"] ? f[i]["onboard_track_id"].as<std::uint32_t>() : 0u, true};
            break;
          }
        }
      } catch (const YAML::Exception &) {
      }
      trackDone(last);
    }
    task_manager::say("ExecuteStep", "✓ " + name + (r->detail.empty() ? "" : "：" + r->detail));
    return BT::NodeStatus::SUCCESS;
  }
  // 取消不是我們要的（例如別人對 adapter 送了新的 goal）：當成通訊問題，交還重新競標
  const std::string code = !r->failure_code.empty() ? r->failure_code : r->status == 3 ? "E_TIMEOUT" : "E_COMM";
  return fail(code, r->detail.empty() ? (r->status == 2 ? "被取消" : "失敗") : r->detail);
}

inline void ExecuteStep::watchTarget()
{
  const std::optional<StepTarget> got = port_->target(token_);
  if (!got || !got->locked) {
    return;
  }
  const StepTarget t = *got;   // 複製成值再用（GCC 13 對 optional 的 -> 報 -Wdangling-pointer 誤報）
  if (!locked_sent_) {
    locked_sent_ = true;
    port_->progress(req_.task_id, phase::EXECUTING, req_.step_index, "target_locked");
    task_manager::say("ExecuteStep", "track 鎖定目標（" + std::to_string(t.x).substr(0, 6) + ", " +
      std::to_string(t.y).substr(0, 6) + "）");
  }
  const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
  const bool moved = !localized_ || std::hypot(t.x - loc_x_, t.y - loc_y_) >= kLocalizeMoveM;
  if (moved && (!localized_ || now - loc_t_ >= std::chrono::duration<double>(kLocalizeMinPeriodS))) {
    port_->localize(req_.task_id, t.x, t.y, t.track_id);
    localized_ = true;
    loc_x_ = t.x;
    loc_y_ = t.y;
    loc_t_ = now;
  }
  saveMemo();
}

inline void ExecuteStep::saveMemo()
{
  memo_.task_id = req_.task_id;
  memo_.step = req_.step_index;
  memo_.locked_sent = locked_sent_;
  memo_.localized = localized_;
  memo_.x = loc_x_;
  memo_.y = loc_y_;
  memo_.t = loc_t_;
}

inline void ExecuteStep::trackDone(const std::optional<StepTarget> & last, bool claim)
{
  if (!claim) {
    saveMemo();
    return;
  }
  if (!locked_sent_) {
    locked_sent_ = true;
    port_->progress(req_.task_id, phase::EXECUTING, req_.step_index, "target_locked");
  }
  port_->progress(req_.task_id, phase::EXECUTING, req_.step_index, "has_observation");
  // 鎖定期間已經送過、目標也沒再移動 kLocalizeMoveM：不重送（每次閘道都會改版）
  if (last && (!localized_ || std::hypot(last->x - loc_x_, last->y - loc_y_) >= kLocalizeMoveM)) {
    port_->localize(req_.task_id, last->x, last->y, last->track_id);
    localized_ = true;
    loc_x_ = last->x;
    loc_y_ = last->y;
  }
  saveMemo();
}

inline void ExecuteStep::onHalted()
{
  if (stage_ == Stage::SENT && port_) {
    port_->cancel(token_);
    task_manager::preemptLatencyNote("ExecuteStep");
    task_manager::say("ExecuteStep", "■ 第 " + std::to_string(req_.step_index) + " 步 " + req_.action + " halt → 取消 goal");
  }
  stage_ = Stage::DONE;
}

inline BT::NodeStatus HandleStepFailure::tick()
{
  using task_manager::g_ctx;
  const auto in = getInput<task_manager::Waypoint>("waypoint");
  if (!in || g_ctx.abort_requested) {
    return BT::NodeStatus::FAILURE;
  }
  const std::string id = in.value().id;
  std::string why = g_ctx.last_error.empty() ? "INTERNAL_ERROR" : g_ctx.last_error;
  if (!task_manager::isExternal(id)) {
    // 例行巡邏的點（2026-11-26）：不回報。平台出事、adapter 不在 → 這一輪中止（node 層等平台恢復再接著巡）；
    // 其他失敗（逾時等）跳過這個點、走下一個
    g_ctx.last_error.clear();
    for (const char * stop : {"E_LOW_BATTERY", "E_SAFETY_STOP", "E_COMM"}) {
      if (why.rfind(stop, 0) == 0) {
        g_ctx.abort_waypoint = id;
        task_manager::say("HandleStepFail", "■ 巡邏點 " + id + " 中止這一輪：" + why);
        return BT::NodeStatus::FAILURE;
      }
    }
    g_ctx.results.push_back({id, "patrol", "FAILED", why});
    task_manager::say("HandleStepFail", "⚠ 巡邏點 " + id + " 失敗、跳過：" + why);
    return BT::NodeStatus::SUCCESS;
  }
  // 被人用遙控器、地面站接管：照狗的 PREEMPTED_BY_MANUAL（5 s 不接、不算失敗），不用 E_SAFETY_STOP（STOPPED）
  if (why.find("PREEMPTED_BY_MANUAL") != std::string::npos) {
    why = "PREEMPTED_BY_MANUAL";
  }
  if (task_manager::hasPrefix(id, "cbba_")) {
    if (g_ctx.task_result_pub) {
      g_ctx.task_result_pub(task_manager::externalTaskId(id), false, why);
    }
    task_manager::say("HandleStepFail", "→ task_result  task " + std::to_string(task_manager::externalTaskId(id)) +
      " 交還 CBBA：" + why);
  } else if (task_manager::hasPrefix(id, "manual_")) {
    g_ctx.manual_active = false;
    task_manager::say("HandleStepFail", "平板任務 " + std::to_string(task_manager::externalTaskId(id)) + " 失敗：" + why +
      "，解除人工接管");
  }
  g_ctx.last_error.clear();
  setOutput("current", std::uint64_t{0});
  setOutput("active", std::uint64_t{0});
  return BT::NodeStatus::SUCCESS;
}

inline void registerStepLeaves(BT::BehaviorTreeFactory & factory)
{
  factory.registerNodeType<ExecuteStep>("ExecuteStep");
  factory.registerNodeType<HandleStepFailure>("HandleStepFailure");
}

}  // namespace uav_px4_bt
