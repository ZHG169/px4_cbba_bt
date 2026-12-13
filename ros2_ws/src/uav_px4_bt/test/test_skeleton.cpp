// 無人機的正式 BT（trees/uav_mission.xml：機器狗端骨架＋ExecuteStep，skeleton/step_leaves.hpp）用假的 adapter 跑，不開 ROS；
// 後半是 uav_adapter 用的樹外飛行（UavFlight，假平台見 fake_platform.hpp）。
// node 層（uav_task_manager_node.cpp）的 onCurrentTask、revise、releaseExternal 用同樣的純函式在這裡重做一份：
// insertExternal／cancelExternal 寫黑板 → 立刻 tick（kick）；每拍後用 waypointInHand 記「手上的點」。
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <behaviortree_cpp/bt_factory.h>
#include <rcutils/logging.h>

#include "fake_platform.hpp"
#include "uav_px4_bt/bt_nodes.hpp"
#include "uav_px4_bt/skeleton/bt_nodes.hpp"
#include "uav_px4_bt/skeleton/external_task.hpp"
#include "uav_px4_bt/skeleton/step_leaves.hpp"
#include "uav_px4_bt/skeleton/uav_flight.hpp"

using namespace uav_px4_bt;
using task_manager::g_ctx;
using task_manager::Waypoint;

namespace
{
using uav_px4_bt::test::FakePlatform;

struct Reported
{
  std::uint64_t task_id;
  bool success;
  std::string detail;
  std::uint8_t reason;
};

struct Progress
{
  std::uint64_t task_id;
  std::uint8_t phase;
  std::uint32_t step;
  std::string milestone;
};

// 假的 adapter：記下送出的 goal，結果由測試決定（reply）；gate 由測試設定
class FakePort : public StepPort
{
public:
  std::uint64_t send(const StepRequest & req) override
  {
    if (!server_up) {
      return 0;
    }
    sent.push_back(req);
    open_.push_back(++token_);
    return token_;
  }
  void cancel(std::uint64_t token) override
  {
    cancelled.push_back(token);
    open_.erase(std::remove(open_.begin(), open_.end(), token), open_.end());
    replies_.erase(token);
  }
  std::optional<StepReply> poll(std::uint64_t token) override
  {
    const auto it = replies_.find(token);
    if (it == replies_.end()) {
      return std::nullopt;
    }
    const StepReply r = it->second;
    replies_.erase(it);
    return r;
  }
  GateState gate(std::uint64_t, std::uint32_t step, bool & sync, std::string & waiting) override
  {
    const auto it = gates.find(step);
    if (it == gates.end()) {
      return GateState::OPEN;
    }
    sync = sync_steps.count(step) > 0;
    waiting = "role 0: arrived";
    return it->second;
  }
  void progress(std::uint64_t task_id, std::uint8_t ph, std::uint32_t step, const std::string & m) override
  {
    progresses.push_back({task_id, ph, step, m});
  }
  void localize(std::uint64_t task_id, double x, double y, std::uint32_t track_id) override
  {
    localized.push_back({task_id, x, y, track_id});
  }
  std::optional<StepTarget> target(std::uint64_t token) override
  {
    if (open_.empty() || open_.back() != token || !current_target) {
      return std::nullopt;
    }
    return current_target;
  }
  bool handedOver(std::uint64_t) override {return handed_over;}

  // 目前最後送出、還沒結束的 goal 回結果
  void reply(std::uint8_t status, const std::string & code = "", const std::string & detail = "",
    const std::string & findings = "[]")
  {
    ASSERT_FALSE(open_.empty());
    replies_[open_.back()] = StepReply{status, code, detail, findings};
    open_.pop_back();
  }
  bool idle() const {return open_.empty();}

  bool server_up{true};
  std::vector<StepRequest> sent;
  std::vector<std::uint64_t> cancelled;
  std::vector<Progress> progresses;
  struct Localized { std::uint64_t task_id; double x, y; std::uint32_t track_id; };
  std::vector<Localized> localized;
  std::optional<StepTarget> current_target;   // 最後送出、還沒結束的 goal 的 feedback 目標（track）
  bool handed_over{false};                    // 同組的後一棒已看到目標（teammates）
  std::map<std::uint32_t, GateState> gates;
  std::map<std::uint32_t, bool> sync_steps;

private:
  std::uint64_t token_{0};
  std::vector<std::uint64_t> open_;
  std::map<std::uint64_t, StepReply> replies_;
};

// go_to（有 location）→ inspect（沒寫 location：任務的位置）
const char * kSpec =
  R"({"template":"fire_response","role":"aerial_overwatch","steps":[)"
  R"({"action":"go_to","location":{"x":10,"y":2,"z":0}},)"
  R"({"action":"inspect","object":"fire","params":{"duration_s":10,"mode":"rgb"}}]})";

class StepTreeTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rcutils_logging_set_default_logger_level(RCUTILS_LOG_SEVERITY_ERROR);   // say() 靜音
    g_ctx = task_manager::Ctx{};
    g_ctx.task_result_pub = [this](std::uint64_t id, bool ok, const std::string & detail) {
        reported.push_back({id, ok, detail, task_manager::failureReason(ok, detail)});
      };
    task_manager::registerAll(factory);
    registerStepLeaves(factory);
    waypoints = std::make_shared<std::deque<Waypoint>>();
    bb = BT::Blackboard::create();
    bb->set("waypoints", waypoints);
    bb->set("current_task_id", std::uint64_t{0});
    bb->set("active_task_id", std::uint64_t{0});
    bb->set<StepPort *>("step_port", &port);
    tree = std::make_unique<BT::Tree>(factory.createTreeFromFile(UAV_MISSION_FILE, bb));
  }

  void TearDown() override {g_ctx = task_manager::Ctx{};}

  // node 層的 onTick（任務部分）：佇列有點才開跑，跑完（不是哨兵那一拍）就結束。
  // LoopTask／LoopWaypoint 每拍只 tick 子節點一次：一步做完，下一拍才開始下一步
  void tick()
  {
    if (!running) {
      if (waypoints->empty()) {
        return;
      }
      g_ctx.reset();
      running = true;
    }
    ++g_ctx.tick;
    last = task_manager::tickOrAbort(*tree);
    const bool sentinel = last == BT::NodeStatus::FAILURE && !g_ctx.emergency;
    if (last != BT::NodeStatus::RUNNING && !sentinel) {
      running = false;
      ++finished;
      in_hand.reset();
    } else {
      in_hand = task_manager::waypointInHand(*tree);
    }
  }

  void ticks(int n)
  {
    for (int i = 0; i < n; ++i) {
      tick();
    }
  }

  const Waypoint * active(Waypoint & buf) {return in_hand ? &(buf = *in_hand) : nullptr;}

  // node 層的 onCurrentTask（新任務）
  void dispatch(std::uint64_t id, const std::string & spec = kSpec, std::uint16_t revision = 1)
  {
    std::uint64_t cur = bb->get<std::uint64_t>("current_task_id");
    std::string err;
    const auto wp = makeSpecWaypoint("cbba_", id, revision, spec, 0, 4.0, -3.0, 0.0, err);
    ASSERT_TRUE(wp.has_value()) << err;
    Waypoint buf;
    task_manager::insertExternal(*waypoints, active(buf), *wp, id, cur);
    bb->set("current_task_id", cur);
    ticks(2);   // kick（哨兵 FAILURE 一次、halt 手上的）＋下一拍（新任務的第一步送出）
  }

  // node 層的 revise：從手上那一步起照新的 steps，哨兵 halt 舊的
  void revise(std::uint64_t id, const std::string & spec, std::uint16_t revision, std::size_t from)
  {
    std::uint64_t cur = bb->get<std::uint64_t>("current_task_id");
    std::string err;
    const auto wp = makeSpecWaypoint("cbba_", id, revision, spec, from, 4.0, -3.0, 0.0, err);
    ASSERT_TRUE(wp.has_value()) << err;
    Waypoint buf;
    task_manager::insertExternal(*waypoints, active(buf), *wp, id, cur);
    bb->set("current_task_id", cur);
    bb->set("active_task_id", std::uint64_t{0});
    ticks(2);
  }

  void cancelCbba()
  {
    std::uint64_t cur = bb->get<std::uint64_t>("current_task_id");
    Waypoint buf;
    if (task_manager::cancelExternal(*waypoints, active(buf), "cbba_", cur)) {
      bb->set("current_task_id", cur);
      tick();
    }
  }

  std::vector<std::uint8_t> phases() const
  {
    std::vector<std::uint8_t> out;
    for (const auto & p : port.progresses) {
      out.push_back(p.phase);
    }
    return out;
  }

  FakePort port;
  BT::BehaviorTreeFactory factory;
  BT::Blackboard::Ptr bb;
  std::shared_ptr<std::deque<Waypoint>> waypoints;
  std::unique_ptr<BT::Tree> tree;
  std::vector<Reported> reported;
  std::optional<Waypoint> in_hand;
  bool running{false};
  int finished{0};
  BT::NodeStatus last{BT::NodeStatus::IDLE};
};
}  // namespace

TEST(SpecWaypoint, StepsBecomeTasksWithReportLast)
{
  // spec 的每一步一個 Task（task_id、revision、step_index、object、location_json、params_json），最後 report_result；
  // inspect 沒寫 location 用任務的位置
  std::string err;
  const auto w = makeSpecWaypoint("cbba_", 0x00C8000100000007ull, 3, kSpec, 0, 4.0, -3.0, 0.0, err);
  ASSERT_TRUE(w.has_value()) << err;
  EXPECT_EQ(w->id, "cbba_" + std::to_string(0x00C8000100000007ull));
  ASSERT_EQ(w->tasks.size(), 3u);
  EXPECT_EQ(w->tasks[0].action, "go_to");
  EXPECT_EQ(w->tasks[0].get("location_json"), R"({"x":10,"y":2,"z":0})");
  EXPECT_EQ(w->tasks[0].get("revision"), "3");
  EXPECT_EQ(w->tasks[1].action, "inspect");
  EXPECT_EQ(w->tasks[1].get("step_index"), "1");
  EXPECT_EQ(w->tasks[1].get("object"), "fire");
  EXPECT_EQ(w->tasks[1].get("params_json"), R"({"duration_s":10,"mode":"rgb"})");
  EXPECT_NE(w->tasks[1].get("location_json").find("\"x\":4.0"), std::string::npos);
  EXPECT_EQ(w->tasks[2].action, "report_result");
  // 從第 1 步起（改版）：只有 inspect＋report_result，step_index 照原本的
  const auto from1 = makeSpecWaypoint("cbba_", 1, 4, kSpec, 1, 0, 0, 0, err);
  ASSERT_TRUE(from1.has_value());
  ASSERT_EQ(from1->tasks.size(), 2u);
  EXPECT_EQ(from1->tasks[0].get("step_index"), "1");
}

TEST(SpecWaypoint, BadSpecsAreRejected)
{
  // 舊型任務（spec 空）、沒有 steps、某一步沒有 action、不是 JSON → 做不了（node 層回 E_PRECONDITION）
  std::string err;
  EXPECT_FALSE(makeSpecWaypoint("cbba_", 1, 0, "", 0, 0, 0, 0, err).has_value());
  EXPECT_FALSE(makeSpecWaypoint("cbba_", 1, 0, R"({"steps":[]})", 0, 0, 0, 0, err).has_value());
  EXPECT_FALSE(makeSpecWaypoint("cbba_", 1, 0, R"({"steps":[{"params":{}}]})", 0, 0, 0, 0, err).has_value());
  EXPECT_FALSE(makeSpecWaypoint("cbba_", 1, 0, R"({"steps":[{"action":"go_to")", 0, 0, 0, 0, err).has_value());
  EXPECT_FALSE(err.empty());
}

TEST(SpecWaypoint, JsonKeepsStringsQuoted)
{
  // 原本加引號的字串（"5"）照字串、數字原樣、巢狀的物件與陣列
  const YAML::Node n = YAML::Load(R"({"a":"5","b":5,"c":[1,"x",true],"d":{"e":null}})");
  EXPECT_EQ(toJson(n), R"({"a":"5","b":5,"c":[1,"x",true],"d":{"e":null}})");
}

TEST(SpecWaypoint, ManualIsGoToThenWait)
{
  const Waypoint w = makeManualWaypoint(9, 3.0, 4.0, 12.0);
  EXPECT_EQ(w.id, "manual_9");
  ASSERT_EQ(w.tasks.size(), 3u);
  EXPECT_EQ(w.tasks[0].action, "go_to");
  EXPECT_EQ(w.tasks[1].action, "wait");
  EXPECT_NE(w.tasks[1].get("params_json").find("duration_s"), std::string::npos);
  EXPECT_EQ(w.tasks[2].action, "report_result");
  EXPECT_EQ(makeManualWaypoint(9, 0, 0, 0.0).tasks.size(), 2u);   // 不停留：go_to → report_result
}

TEST(SpecWaypoint, FailureCodeIsTakenFromDetail)
{
  EXPECT_EQ(failureCodeOf("E_TIMEOUT 超過 40 s"), "E_TIMEOUT");
  EXPECT_EQ(failureCodeOf("E_PRECONDITION BAD_SPEC: x"), "E_PRECONDITION");
  EXPECT_EQ(failureCodeOf("PREEMPTED_BY_MANUAL"), "");
}

TEST_F(StepTreeTest, StepsRunInOrderAndReportOnce)
{
  // 指派 → go_to 送給 adapter（EN_ROUTE）→ 成功（ARRIVED、arrived）→ inspect（EXECUTING、started）→ 成功（has_observation）
  // → task_result 成功一次、兩個 id 歸零 → 樹結束
  dispatch(0x00010001);
  ASSERT_EQ(port.sent.size(), 1u);
  EXPECT_EQ(port.sent[0].action, "go_to");
  EXPECT_EQ(port.sent[0].task_id, 0x00010001u);
  EXPECT_EQ(port.sent[0].revision, 1u);
  ticks(5);
  EXPECT_EQ(port.sent.size(), 1u);   // 結果還沒到：不送下一步
  port.reply(0);
  ticks(2);
  ASSERT_EQ(port.sent.size(), 2u);
  EXPECT_EQ(port.sent[1].action, "inspect");
  EXPECT_EQ(port.sent[1].step_index, 1u);
  EXPECT_EQ(port.sent[1].object, "fire");
  EXPECT_TRUE(reported.empty());
  port.reply(0);
  ticks(6);
  ASSERT_EQ(reported.size(), 1u);
  EXPECT_TRUE(reported[0].success);
  EXPECT_FALSE(running);
  EXPECT_EQ(finished, 1);
  EXPECT_EQ(bb->get<std::uint64_t>("current_task_id"), 0u);
  EXPECT_EQ(bb->get<std::uint64_t>("active_task_id"), 0u);
  EXPECT_EQ(phases(), (std::vector<std::uint8_t>{phase::EN_ROUTE, phase::ARRIVED, phase::EXECUTING, phase::EXECUTING}));
  EXPECT_EQ(port.progresses[1].milestone, "arrived");
  EXPECT_EQ(port.progresses[2].milestone, "started");
  EXPECT_EQ(port.progresses[3].milestone, "has_observation");
}

TEST_F(StepTreeTest, StepFailureHandsBackWithFailureCodeAndSkipsTheRest)
{
  // adapter 回失敗（逾時）→ 後面的步驟不做，task_result 失敗、detail 開頭是失敗碼（cbba_node 照它排除）
  dispatch(0x00010002);
  port.reply(3, "E_TIMEOUT", "超過 40 s");
  ticks(3);
  ASSERT_EQ(reported.size(), 1u);
  EXPECT_FALSE(reported[0].success);
  EXPECT_EQ(failureCodeOf(reported[0].detail), "E_TIMEOUT");
  EXPECT_EQ(port.sent.size(), 1u);
  EXPECT_FALSE(running);
  EXPECT_EQ(bb->get<std::uint64_t>("current_task_id"), 0u);
}

TEST_F(StepTreeTest, TakeoverIsHandedBackAsPreempted)
{
  // 被人用遙控器接管：adapter 回 E_SAFETY_STOP（PREEMPTED_BY_MANUAL）→ 照狗的 PREEMPTED（5 s 不接、不算失敗）
  dispatch(0x00010003);
  port.reply(1, "E_SAFETY_STOP", "平台在 EMERGENCY（PREEMPTED_BY_MANUAL）");
  ticks(2);
  ASSERT_EQ(reported.size(), 1u);
  EXPECT_EQ(reported[0].detail, "PREEMPTED_BY_MANUAL");
  EXPECT_EQ(reported[0].reason, task_manager::reason::PREEMPTED);
}

TEST_F(StepTreeTest, NewTaskPreemptsWithinOneTickAndCancelsGoal)
{
  // 執行中換任務：同一拍哨兵 halt → 取消舊的 goal；舊的不回報；下一拍新任務的第一步送出
  dispatch(0x00010004);
  ASSERT_EQ(port.sent.size(), 1u);
  dispatch(0x00010005);
  EXPECT_EQ(port.cancelled.size(), 1u);
  ASSERT_EQ(port.sent.size(), 2u);
  EXPECT_EQ(port.sent[1].task_id, 0x00010005u);
  EXPECT_TRUE(reported.empty());
}

TEST_F(StepTreeTest, CancelHaltsWithoutReport)
{
  // CBBA 取消（current_task 0）：halt → 取消 goal，不回報
  dispatch(0x00010006);
  cancelCbba();
  ticks(2);
  EXPECT_EQ(port.cancelled.size(), 1u);
  EXPECT_TRUE(reported.empty());
  EXPECT_FALSE(running);
}

TEST_F(StepTreeTest, GateBlocksUntilOpenThenRuns)
{
  // 第 1 步有 wait_for、還沒滿足：go_to 做完後停住、只回報一次 BLOCKED、不送 goal；gate 開了才送 inspect
  port.gates[1] = GateState::WAITING;
  dispatch(0x00010007);
  port.reply(0);
  ticks(10);
  EXPECT_EQ(port.sent.size(), 1u);
  EXPECT_TRUE(running);
  const auto ph = phases();
  EXPECT_EQ(std::count(ph.begin(), ph.end(), phase::BLOCKED), 1);
  port.gates[1] = GateState::OPEN;
  tick();
  ASSERT_EQ(port.sent.size(), 2u);
  EXPECT_EQ(port.sent[1].action, "inspect");
}

TEST_F(StepTreeTest, SyncGateReportsArrivedWaiting)
{
  // 會合點：到了在等同伴 → ARRIVED_WAITING（cbba_node 自動加 sync_reached）
  port.gates[1] = GateState::WAITING;
  port.sync_steps[1] = true;
  dispatch(0x00010008);
  port.reply(0);
  ticks(3);
  EXPECT_EQ(phases().back(), phase::ARRIVED_WAITING);
}

TEST_F(StepTreeTest, RevisionRedoesFromStepInHand)
{
  // 執行到第 1 步（inspect）時改版：取消手上的 goal，照新的 steps 從第 1 步重做（go_to 不重做），最後只回報一次
  dispatch(0x00010009);
  port.reply(0);
  ticks(2);
  ASSERT_EQ(port.sent.size(), 2u);
  const std::string moved =
    R"({"steps":[{"action":"go_to","location":{"x":20,"y":2}},{"action":"inspect","location":{"x":20,"y":2}}]})";
  revise(0x00010009, moved, 2, 1);
  EXPECT_EQ(port.cancelled.size(), 1u);
  ASSERT_EQ(port.sent.size(), 3u);
  EXPECT_EQ(port.sent[2].action, "inspect");
  EXPECT_EQ(port.sent[2].revision, 2u);
  EXPECT_NE(port.sent[2].location_json.find("20"), std::string::npos);
  port.reply(0);
  ticks(6);
  ASSERT_EQ(reported.size(), 1u);
  EXPECT_TRUE(reported[0].success);
}

TEST_F(StepTreeTest, AdapterMissingHandsBackWithComm)
{
  // adapter 不在（execute_step 沒有 server）→ E_COMM（暫時的，可以再試）
  port.server_up = false;
  dispatch(0x0001000A);
  ticks(2);
  ASSERT_EQ(reported.size(), 1u);
  EXPECT_EQ(failureCodeOf(reported[0].detail), "E_COMM");
  EXPECT_EQ(reported[0].reason, task_manager::reason::TRANSIENT);
}

TEST_F(StepTreeTest, ManualPointDoesNotReportToCbbaNorProgress)
{
  // 人工指派：go_to → wait，做完解除 manual_active，不發 task_result、task_progress
  std::uint64_t cur = 0;
  g_ctx.manual_active = true;
  Waypoint buf;
  task_manager::insertExternal(*waypoints, active(buf), makeManualWaypoint(5, 1.0, 2.0, 3.0), 5, cur);
  bb->set("current_task_id", cur);
  ticks(2);
  ASSERT_EQ(port.sent.size(), 1u);
  EXPECT_EQ(port.sent[0].task_id, 0u);
  port.reply(0);
  ticks(2);
  ASSERT_EQ(port.sent.size(), 2u);
  EXPECT_EQ(port.sent[1].action, "wait");
  port.reply(0);
  ticks(6);
  EXPECT_TRUE(reported.empty());
  EXPECT_TRUE(port.progresses.empty());
  EXPECT_FALSE(g_ctx.manual_active);
}

TEST_F(StepTreeTest, EmergencyHaltsTreeAndCancelsGoal)
{
  // 急停：IsEmergency 讓樹 FAILURE（不是哨兵）→ halt、取消 goal、任務結束（node 層用 EMERGENCY 交還）
  dispatch(0x0001000B);
  g_ctx.emergency = true;
  tick();
  EXPECT_FALSE(running);
  EXPECT_EQ(port.cancelled.size(), 1u);
}

TEST(SpecWaypoint, PatrolPointIsGoToThenInspect)
{
  // 例行巡邏的點：id 是點名（不是外部點）、go_to → inspect dwell 秒，task_id 0（不回報）、沒有 report_result
  const Waypoint w = makePatrolWaypoint({"G1", -25.0, -7.5}, 4.0, 8.0);
  EXPECT_EQ(w.id, "G1");
  EXPECT_FALSE(task_manager::isExternal(w.id));
  ASSERT_EQ(w.tasks.size(), 2u);
  EXPECT_EQ(w.tasks[0].action, "go_to");
  EXPECT_EQ(w.tasks[0].get("task_id"), "0");
  EXPECT_NE(w.tasks[0].get("params_json").find("altitude_m"), std::string::npos);
  EXPECT_EQ(w.tasks[1].action, "inspect");
  EXPECT_NE(w.tasks[1].get("params_json").find("duration_s"), std::string::npos);
}

namespace
{
// node 層的 startPatrol：一輪巡邏的點放進佇列
void loadRoute(std::deque<Waypoint> & q)
{
  for (const char * n : {"G1", "G2", "G3"}) {
    q.push_back(makePatrolWaypoint({n, 1.0, 2.0}, 3.0, 0.0));
  }
}
}  // namespace

TEST_F(StepTreeTest, PatrolRunsQuietlyAndTaskInterruptsThenResumes)
{
  // 例行巡邏：巡邏點交給 adapter（task_id 0）、不回報、不發進度；巡到一半來了 CBBA 任務 → 取消巡邏點的 goal、先做任務、
  // 回報一次 → 接著巡被打斷的那個點
  loadRoute(*waypoints);
  ticks(1);
  ASSERT_EQ(port.sent.size(), 1u);
  EXPECT_EQ(port.sent[0].task_id, 0u);
  EXPECT_EQ(port.sent[0].action, "go_to");
  port.reply(0);
  ticks(2);
  ASSERT_EQ(port.sent.size(), 2u);
  EXPECT_EQ(port.sent[1].action, "inspect");   // G1 懸停中
  dispatch(0x0001000C);
  EXPECT_EQ(port.cancelled.size(), 1u);
  ASSERT_EQ(port.sent.size(), 3u);
  EXPECT_EQ(port.sent[2].task_id, 0x0001000Cu);
  port.reply(0);
  ticks(2);
  port.reply(0);
  ticks(4);
  ASSERT_EQ(reported.size(), 1u);
  EXPECT_TRUE(reported[0].success);
  // 任務做完：回到 G1（被打斷的點從頭再做）
  ASSERT_EQ(port.sent.size(), 5u);
  EXPECT_EQ(port.sent.back().task_id, 0u);
  EXPECT_EQ(port.sent.back().action, "go_to");
  EXPECT_TRUE(running);
  for (const auto & pr : port.progresses) {
    EXPECT_EQ(pr.task_id, 0x0001000Cu);   // 進度只有 CBBA 任務的
  }
}

TEST_F(StepTreeTest, PatrolPointFailureSkipsButPlatformStopAbortsRound)
{
  // 巡邏點逾時：跳過、走下一個點；adapter 回 E_LOW_BATTERY：這一輪中止（node 層等平台恢復再巡）
  loadRoute(*waypoints);
  ticks(1);
  port.reply(3, "E_TIMEOUT", "超過");
  ticks(2);
  ASSERT_EQ(port.sent.size(), 2u);
  EXPECT_EQ(port.sent[1].action, "go_to");   // G2
  EXPECT_TRUE(running);
  port.reply(1, "E_LOW_BATTERY", "低電量返航");
  tick();   // 只 tick 一次：這個測試的 tick() 不像 node 的 finish() 會清空佇列，再 tick 會把剩下的 G3 當成新的一輪開跑
  EXPECT_FALSE(running);
  EXPECT_TRUE(g_ctx.aborted);   // MarkMissionAborted：node 層當成 POLICY_ABORT，等 patrol_backoff_s 再巡
  EXPECT_TRUE(reported.empty());
}

TEST(PatrolReservation, PickSkipsPointsReservedByOthers)
{
  // 巡邏點預約（2026-11-27，D7）：從下一個點起依序，跳過別台預約的點；全部被預約 → 沒有（原地等）
  const std::vector<std::uint16_t> ids{11, 22, 33};
  EXPECT_EQ(pickPatrolPoint(ids, 1, {}), std::optional<std::size_t>(1));
  EXPECT_EQ(pickPatrolPoint(ids, 1, {{2, 22}}), std::optional<std::size_t>(2));          // G2 被 uav2 預約 → G3
  EXPECT_EQ(pickPatrolPoint(ids, 2, {{2, 33}, {3, 11}}), std::optional<std::size_t>(1));  // 繞回去找
  EXPECT_FALSE(pickPatrolPoint(ids, 0, {{2, 11}, {3, 22}, {4, 33}}).has_value());
}

TEST(PatrolReservation, ConflictYieldsToSmallerId)
{
  // 兩台同時預約同一點：機號大的讓；別台預約別的點不算
  EXPECT_TRUE(patrolConflict(22, 3, {{2, 22}}));
  EXPECT_FALSE(patrolConflict(22, 2, {{3, 22}}));
  EXPECT_FALSE(patrolConflict(22, 3, {{2, 33}}));
}

TEST_F(StepTreeTest, TrackDeclaresTargetLocalized)
{
  // 入侵範本的空中監看（2026-11-28）：track 成功 → target_locked、has_observation，並用 findings 的目標位置宣告已定位
  // （incident_update，前後包夾的狗等 target_localized）
  dispatch(0x0001000D, R"({"steps":[{"action":"track","object":"person","location":{"x":-10,"y":15}}]})");
  ASSERT_EQ(port.sent.size(), 1u);
  EXPECT_EQ(port.sent[0].action, "track");
  port.reply(0, "", "跟了 5 s", R"([{"kind":"track","object":"person","x":-8.5,"y":15.2}])");
  ticks(3);
  ASSERT_EQ(port.localized.size(), 1u);
  EXPECT_EQ(port.localized[0].task_id, 0x0001000Du);
  EXPECT_DOUBLE_EQ(port.localized[0].x, -8.5);
  bool locked = false;
  for (const auto & p : port.progresses) {
    locked = locked || p.milestone == "target_locked";
  }
  EXPECT_TRUE(locked);
}

TEST_F(StepTreeTest, TrackReportsMovingTargetWhileLocked)
{
  // M3（2026-12-02）：track 執行中，adapter 的 feedback 有目標、跟上了 → target_locked 一次、incident_update 一次（帶機上編號）；
  // 目標移動 < 3 m 不重送；移動 ≥ 3 m 而且離上次 ≥ 1 s 再送；最後成功時目標沒再移動就不重送
  dispatch(0x0001000E, R"({"steps":[{"action":"track","object":"person:trk_88","location":{"x":-10,"y":15}}]})");
  ASSERT_EQ(port.sent.size(), 1u);
  port.current_target = StepTarget{-9.0, 15.0, 1088, false};   // 看到了、還沒跟上
  ticks(3);
  EXPECT_TRUE(port.localized.empty());
  port.current_target = StepTarget{-9.0, 15.0, 1088, true};
  ticks(3);
  ASSERT_EQ(port.localized.size(), 1u);
  EXPECT_EQ(port.localized[0].track_id, 1088u);
  int locked = 0;
  for (const auto & p : port.progresses) {
    locked += p.milestone == "target_locked";
  }
  EXPECT_EQ(locked, 1);
  port.current_target = StepTarget{-8.0, 15.5, 1088, true};    // 動了不到 3 m
  ticks(3);
  EXPECT_EQ(port.localized.size(), 1u);
  port.current_target = StepTarget{-4.0, 16.0, 1088, true};    // 動了 5 m，但離上次不到 1 s
  ticks(3);
  EXPECT_EQ(port.localized.size(), 1u);
  std::this_thread::sleep_for(std::chrono::milliseconds(1100));
  ticks(3);
  ASSERT_EQ(port.localized.size(), 2u);
  EXPECT_DOUBLE_EQ(port.localized[1].x, -4.0);
  port.reply(0, "", "跟了 30 s", R"([{"kind":"track","object":"person:trk_88","onboard_track_id":1088,"x":-3.5,"y":16.0}])");
  ticks(3);
  EXPECT_EQ(port.localized.size(), 2u);   // 最後的位置離上次 < 3 m：不重送
  locked = 0;
  for (const auto & p : port.progresses) {
    locked += p.milestone == "target_locked";
  }
  EXPECT_EQ(locked, 1);
}

TEST_F(StepTreeTest, TrackHandsOverWhenSuccessorObservesTarget)
{
  // M3 第 3 項（2026-12-02）：track 跟到同組的後一棒看到目標（teammates）就結束：取消 adapter 的 goal、這一步成功、
  // 報 has_observation；目標從上次定位又動了 ≥ 3 m 時用最後的 feedback 再定位一次；整個任務回報成功
  dispatch(0x0001000F, R"({"steps":[{"action":"track","object":"person","location":{"x":-10,"y":15},"params":{"duration_s":90}}]})");
  ASSERT_EQ(port.sent.size(), 1u);
  port.current_target = StepTarget{-9.0, 15.0, 1088, true};
  ticks(3);
  ASSERT_EQ(port.localized.size(), 1u);
  EXPECT_TRUE(port.cancelled.empty());   // 還沒交接：照樣跟
  EXPECT_FALSE(port.idle());
  port.current_target = StepTarget{-5.0, 15.0, 1088, true};   // 走了 4 m，還不到 1 s：鎖定期間不送
  ticks(1);
  EXPECT_EQ(port.localized.size(), 1u);
  port.handed_over = true;
  ticks(5);
  ASSERT_EQ(port.cancelled.size(), 1u);
  ASSERT_EQ(port.localized.size(), 2u);   // 交接時的位置離上次 ≥ 3 m：再定位一次
  EXPECT_DOUBLE_EQ(port.localized[1].x, -5.0);
  int observed = 0;
  int locked = 0;
  for (const auto & p : port.progresses) {
    observed += p.milestone == "has_observation";
    locked += p.milestone == "target_locked";
  }
  EXPECT_EQ(observed, 1);
  EXPECT_EQ(locked, 1);
  ASSERT_EQ(reported.size(), 1u);
  EXPECT_TRUE(reported[0].success);
  EXPECT_EQ(reported[0].task_id, 0x0001000Fu);
}

TEST_F(StepTreeTest, TrackHandOverBeforeLockClaimsNothing)
{
  // 2026-12-03（itest 20261203_124521_demo）：無人機還沒跟上（例如參考位置附近兩個人、分不出），後一棒就先看到目標了 →
  // 照樣交接、這一步成功，但不報 target_locked、has_observation，也不送 incident_update（沒看到就不宣告）
  dispatch(0x00010011, R"({"steps":[{"action":"track","object":"person:trk_3","location":{"x":-10,"y":15}}]})");
  ASSERT_EQ(port.sent.size(), 1u);
  ticks(3);                       // adapter 沒有回報目標（還沒接手）
  port.handed_over = true;
  ticks(5);
  ASSERT_EQ(port.cancelled.size(), 1u);
  EXPECT_TRUE(port.localized.empty());
  for (const auto & p : port.progresses) {
    EXPECT_NE(p.milestone, "target_locked");
    EXPECT_NE(p.milestone, "has_observation");
  }
  ASSERT_EQ(reported.size(), 1u);
  EXPECT_TRUE(reported[0].success);
}

TEST_F(StepTreeTest, TrackRevisionDoesNotRepeatLocalize)
{
  // M3 第 4 項（2026-12-02）：track 執行中同一個任務改版（監視器位置更新 → BT 從手上這一步重送）：adapter 沿用鎖定，
  // BT 也沿用回報狀態——不重報 target_locked、目標沒再動 3 m 就不重送 incident_update（否則每次改版閘道都多改一版）
  const char * spec = R"({"steps":[{"action":"track","object":"person:trk_3","location":{"x":-10,"y":15}}]})";
  dispatch(0x00010010, spec);
  ASSERT_EQ(port.sent.size(), 1u);
  port.current_target = StepTarget{-9.0, 15.0, 8001, true};
  ticks(3);
  ASSERT_EQ(port.localized.size(), 1u);
  revise(0x00010010, R"({"steps":[{"action":"track","object":"person:trk_3","location":{"x":-8,"y":15}}]})", 2, 0);
  ticks(3);
  ASSERT_EQ(port.sent.size(), 2u);                    // 新的 goal（adapter 那邊沿用追蹤狀態）
  EXPECT_EQ(port.sent[1].action, "track");
  port.current_target = StepTarget{-8.5, 15.0, 8001, true};   // 動了 0.5 m
  ticks(3);
  EXPECT_EQ(port.localized.size(), 1u);
  int locked = 0;
  for (const auto & p : port.progresses) {
    locked += p.milestone == "target_locked";
  }
  EXPECT_EQ(locked, 1);
}

TEST(FailureReason, UavStopReasons)
{
  // 無人機加的停止原因：60 s 內不再出價（STOPPED），不是永久
  EXPECT_EQ(task_manager::failureReason(false, "BATTERY_RTL"), task_manager::reason::STOPPED);
  EXPECT_EQ(task_manager::failureReason(false, "NOT_AIRBORNE"), task_manager::reason::STOPPED);
  EXPECT_EQ(task_manager::failureReason(false, "NAV_FAILED(TIMEOUT)"), task_manager::reason::TRANSIENT);
  EXPECT_EQ(task_manager::failureReason(false, "NAV_NO_ACK"), task_manager::reason::TRANSIENT);
}

// ===========================================================================
// 樹外的飛行（UavFlight）
// ===========================================================================
namespace
{
class FlightTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    platform.v.valid = true;
    platform.v.ready = true;
    platform.v.battery = 90.0;
    platform.v.position = {0, 0, 0};
    ctx = std::make_unique<UavContext>(platform, UavContextConfig{});
    flight = std::make_unique<UavFlight>(*ctx, 5.0, 20.0, 2.0);
  }

  FlightEvent step()
  {
    platform.velocity_cmd = {};
    const FlightEvent e = flight->update();
    if (flight->phase() == FlightPhase::AIRBORNE) {
      flight->loiter();
    }
    platform.advance(0.05);
    return e;
  }

  template<typename F>
  bool runUntil(F done, double seconds)
  {
    for (double s = 0.0; s < seconds; s += 0.05) {
      if (done(step())) {
        return true;
      }
    }
    return false;
  }

  long countLogs(const std::string & key) const
  {
    return std::count_if(platform.logs.begin(), platform.logs.end(),
             [&](const std::string & l) {return l.find(key) != std::string::npos;});
  }

  FakePlatform platform;
  std::unique_ptr<UavContext> ctx;
  std::unique_ptr<UavFlight> flight;
};
}  // namespace

TEST_F(FlightTest, TakesOffThenLoiters)
{
  // 先送 1 s 零速度才要求 offboard＋解鎖，爬升到 5 m → TOOK_OFF 一次；之後原地懸停
  for (int i = 0; i < 10; ++i) {
    step();
  }
  EXPECT_EQ(platform.arm_requests, 0);
  ASSERT_TRUE(runUntil([](FlightEvent e) {return e == FlightEvent::TOOK_OFF;}, 15.0));
  EXPECT_EQ(platform.arm_requests, 1);
  EXPECT_TRUE(ctx->airborne);
  EXPECT_FALSE(runUntil([](FlightEvent e) {return e != FlightEvent::NONE;}, 3.0));
  EXPECT_NEAR(platform.v.position.z, 5.0, 0.3);
  EXPECT_NEAR(platform.v.position.x, 0.0, 0.1);
  EXPECT_EQ(platform.exec.mode, ExecMode::IDLE);
}

TEST_F(FlightTest, HoldsAtPatrolAltitudeAfterTakeoff)
{
  // 起飛完成時離巡檢高度還差 takeoff_tolerance 以內（SITL：4.71 m）：待命點用巡檢高度，最後停在 5.0 m
  flight = std::make_unique<UavFlight>(*ctx, 5.0, 20.0, -1.0);
  ASSERT_TRUE(runUntil([](FlightEvent e) {return e == FlightEvent::TOOK_OFF;}, 15.0));
  runUntil([](FlightEvent) {return false;}, 10.0);
  EXPECT_NEAR(platform.v.position.z, 5.0, 0.05);
}

TEST_F(FlightTest, NotReadyWaitsWithoutArming)
{
  // 起飛前檢查沒過：只送零速度，不要求解鎖
  platform.v.ready = false;
  EXPECT_FALSE(runUntil([](FlightEvent e) {return e != FlightEvent::NONE;}, 3.0));
  EXPECT_EQ(platform.arm_requests, 0);
}

TEST_F(FlightTest, LowBatteryReturnsToLaunchOnce)
{
  // 在空中、電量 ≤ 20 %：BATTERY_RTL 一次、停止 offboard、RTL 指令最多 3 次；電量回升也不恢復
  ASSERT_TRUE(runUntil([](FlightEvent e) {return e == FlightEvent::TOOK_OFF;}, 15.0));
  platform.v.battery = 19.0;
  EXPECT_EQ(step(), FlightEvent::BATTERY_RTL);
  EXPECT_EQ(flight->phase(), FlightPhase::RTL);
  EXPECT_FALSE(platform.offboard);
  platform.v.battery = 25.0;
  EXPECT_FALSE(runUntil([](FlightEvent e) {return e != FlightEvent::NONE;}, 10.0));
  EXPECT_EQ(platform.rtl_requests, 3);
  EXPECT_EQ(flight->phase(), FlightPhase::RTL);
  EXPECT_EQ(platform.exec.mode, ExecMode::FAULT);
}

TEST_F(FlightTest, LandedAfterTakeoffReportsAndTakesOffAgain)
{
  // 起飛完成後上鎖：LANDED 一次、回到起飛
  ASSERT_TRUE(runUntil([](FlightEvent e) {return e == FlightEvent::TOOK_OFF;}, 15.0));
  platform.v.armed = false;
  platform.v.offboard = false;
  EXPECT_EQ(step(), FlightEvent::LANDED);
  EXPECT_EQ(flight->phase(), FlightPhase::GROUND);
  EXPECT_FALSE(ctx->airborne);
  ASSERT_TRUE(runUntil([](FlightEvent e) {return e == FlightEvent::TOOK_OFF;}, 15.0));
}

TEST_F(FlightTest, LoiterYieldsToBusyNeighbor)
{
  // 待命中，執行任務中的鄰機飛到身邊（1 m/s 飛過來）：讓開、不拉回原來的待命點（不飛回返航點的設定）。
  // CBF 讓路 = 把它當不會讓的障礙物：b = a·v_j − γ h，退到 d² = d_s² + 2 d·v_j/γ ≈ 1.85 m（2026-10-14）
  flight = std::make_unique<UavFlight>(*ctx, 5.0, 20.0, -1.0);
  ASSERT_TRUE(runUntil([](FlightEvent e) {return e == FlightEvent::TOOK_OFF;}, 15.0));
  Neighbor n;
  n.id = 2;
  n.position = {1.0, 0.0, 5.0};
  n.velocity = {-1.0, 0.0, 0.0};
  n.busy = true;
  platform.nbrs = {n};
  runUntil([](FlightEvent) {return false;}, 3.0);
  const double pushed = platform.v.position.x;
  EXPECT_LT(pushed, -0.5);
  platform.nbrs.clear();
  runUntil([](FlightEvent) {return false;}, 3.0);
  EXPECT_NEAR(platform.v.position.x, pushed, 0.5);
}

TEST_F(FlightTest, FarBusyNeighborDoesNotStopHoming)
{
  // 飛回起飛點途中，執行中的鄰機在 10 m 外（CBF 的 influence_radius 設成 12 m 時也一樣）：照常飛回去，不停下讓路
  // （2026-10-19 SITL：uav2 回起飛點途中離懸停監控的 uav1 10 m 就停了 12 s）
  UavContextConfig cfg;
  cfg.cbf.influence_radius = 12.0;
  ctx = std::make_unique<UavContext>(platform, cfg);
  flight = std::make_unique<UavFlight>(*ctx, 5.0, 20.0, 0.0);
  ASSERT_TRUE(runUntil([](FlightEvent e) {return e == FlightEvent::TOOK_OFF;}, 15.0));
  platform.v.position = {12.0, 0.0, 5.0};
  platform.v.velocity = {};
  flight->leaveHold();
  Neighbor n;
  n.id = 2;
  n.position = {12.0, -10.0, 5.0};
  n.busy = true;
  platform.nbrs = {n};
  runUntil([](FlightEvent) {return false;}, 20.0);
  EXPECT_EQ(countLogs("讓路"), 0);
  EXPECT_NEAR(platform.v.position.x, 0.0, 0.5);
  EXPECT_NEAR(platform.v.position.y, 0.0, 0.5);
}

TEST_F(FlightTest, HomingTurnsAroundHoveringBusyNeighborWithoutStopping)
{
  // 飛回起飛點，執行中的鄰機懸停在正前方的航線上（cbba_overrun：uav2 回程經過在 G1 懸停的 uav1）：
  // 不停下讓路，CBF 往右繞過去、保持距離，途中沒有停住超過 1 s（2026-10-20，原本停兩次各約 2 s）
  UavContextConfig cfg;
  cfg.cbf.influence_radius = 12.0;
  ctx = std::make_unique<UavContext>(platform, cfg);
  flight = std::make_unique<UavFlight>(*ctx, 5.0, 20.0, 0.0);
  ASSERT_TRUE(runUntil([](FlightEvent e) {return e == FlightEvent::TOOK_OFF;}, 15.0));
  platform.v.position = {0.0, -12.0, 5.0};
  platform.v.velocity = {};
  flight->leaveHold();
  Neighbor n;
  n.id = 2;
  n.position = {0.0, -6.0, 5.0};
  n.busy = true;
  n.task_hover = true;   // 懸停在任務點＝停住（位置廣播 bit 3）：2026-11-07 起路權看這個，移動中的自己繞開
  platform.nbrs = {n};
  double min_d = 1e9, stopped = 0.0, longest_stop = 0.0;
  for (double s = 0.0; s < 25.0; s += 0.05) {
    step();
    const Vec3 p = platform.v.position;
    min_d = std::min(min_d, std::hypot(p.x - n.position.x, p.y - n.position.y));
    const bool far_from_home = std::hypot(p.x, p.y) > 1.0;
    stopped = far_from_home && std::hypot(platform.v.velocity.x, platform.v.velocity.y) < 0.1 ? stopped + 0.05 : 0.0;
    longest_stop = std::max(longest_stop, stopped);
  }
  EXPECT_EQ(countLogs("讓路"), 0);
  EXPECT_GE(min_d, 0.9 * cfg.cbf.safe_radius);
  EXPECT_LT(longest_stop, 1.0);
  EXPECT_NEAR(platform.v.position.x, 0.0, 0.5);
  EXPECT_NEAR(platform.v.position.y, 0.0, 0.5);
}

TEST_F(FlightTest, IdleSeesFireReportsAndMonitorsThenReturnsHome)
{
  // 待命（飛回起飛點途中）看到新火點：發布地面處置任務一次 → 飛到火點上空監控 → 地面任務結束 → 回到待命、飛回起飛點
  // （2026-10-19 SITL：回程清楚看到 R1 的火，原本只有執行任務的 NavigateTo 會處理）
  ASSERT_TRUE(runUntil([](FlightEvent e) {return e == FlightEvent::TOOK_OFF;}, 15.0));
  FireObservation f;
  f.tag_id = 101;
  f.confidence = 0.95;
  f.frames = 10;
  f.position = {6.0, 3.0, 0.2};
  f.received = platform.t + 1e6;   // 一直是新的
  platform.fires = {f};
  step();
  EXPECT_EQ(countLogs("待命中發現火警"), 1);
  ASSERT_EQ(platform.created.size(), 1u);
  EXPECT_TRUE(flight->monitoringFire());
  runUntil([](FlightEvent) {return false;}, 10.0);
  EXPECT_NEAR(platform.v.position.x, 6.0, 0.3);
  EXPECT_NEAR(platform.v.position.y, 3.0, 0.3);
  EXPECT_EQ(countLogs("在火點上空懸停監控"), 1);
  EXPECT_EQ(platform.created.size(), 1u);   // 同一個火點只報一次
  EXPECT_EQ(platform.exec.mode, ExecMode::EXECUTING);

  platform.closed.insert(platform.created[0].task_id);
  step();
  EXPECT_EQ(countLogs("回到待命"), 1);
  EXPECT_FALSE(flight->monitoringFire());
  runUntil([](FlightEvent) {return false;}, 20.0);
  EXPECT_NEAR(platform.v.position.x, 0.0, 0.3);
  EXPECT_NEAR(platform.v.position.y, 0.0, 0.3);
}

TEST_F(FlightTest, NewTaskStopsIdleFireMonitoring)
{
  // 待命監控火點時 CBBA 派了任務（node 層開始跑樹前呼叫 leaveHold）：結束監控去做任務，地面任務照常給狗
  ASSERT_TRUE(runUntil([](FlightEvent e) {return e == FlightEvent::TOOK_OFF;}, 15.0));
  FireObservation f;
  f.tag_id = 101;
  f.confidence = 0.95;
  f.frames = 10;
  f.position = {4.0, 0.0, 0.2};
  f.received = platform.t + 1e6;
  platform.fires = {f};
  step();
  ASSERT_TRUE(flight->monitoringFire());
  flight->leaveHold();
  EXPECT_FALSE(flight->monitoringFire());
  EXPECT_EQ(countLogs("停止監控火點"), 1);
  EXPECT_EQ(platform.created.size(), 1u);
}

TEST_F(FlightTest, IdleFireWatchCanBeDisabled)
{
  // fire_task.idle_watch_tag = 0：待命時不看火
  flight->setIdleFireWatch(0, 120.0);
  ASSERT_TRUE(runUntil([](FlightEvent e) {return e == FlightEvent::TOOK_OFF;}, 15.0));
  FireObservation f;
  f.tag_id = 101;
  f.confidence = 0.95;
  f.frames = 10;
  f.position = {4.0, 0.0, 0.2};
  f.received = platform.t + 1e6;
  platform.fires = {f};
  runUntil([](FlightEvent) {return false;}, 3.0);
  EXPECT_TRUE(platform.created.empty());
  EXPECT_FALSE(flight->monitoringFire());
}

TEST_F(FlightTest, ReturnsHomeAfterIdleDelay)
{
  // 任務做完停在 (12, 0)：先原地懸停，2 s 後飛回起飛點上空 (0, 0, 5) 待命
  ASSERT_TRUE(runUntil([](FlightEvent e) {return e == FlightEvent::TOOK_OFF;}, 15.0));
  EXPECT_NEAR(flight->home().z, 5.0, 1e-9);
  platform.v.position = {12.0, 0.0, 5.0};
  platform.v.velocity = {};
  flight->leaveHold();
  runUntil([](FlightEvent) {return false;}, 1.5);
  EXPECT_NEAR(platform.v.position.x, 12.0, 0.2);
  runUntil([](FlightEvent) {return false;}, 20.0);
  EXPECT_NEAR(platform.v.position.x, 0.0, 0.3);
  EXPECT_NEAR(platform.v.position.y, 0.0, 0.3);
  EXPECT_NEAR(platform.v.position.z, 5.0, 0.3);
  EXPECT_EQ(platform.exec.mode, ExecMode::IDLE);
}

TEST_F(FlightTest, NegativeDelayStaysWhereItFinished)
{
  // return_home_delay < 0：一直原地懸停
  flight = std::make_unique<UavFlight>(*ctx, 5.0, 20.0, -1.0);
  ASSERT_TRUE(runUntil([](FlightEvent e) {return e == FlightEvent::TOOK_OFF;}, 15.0));
  platform.v.position = {12.0, 0.0, 5.0};
  platform.v.velocity = {};
  flight->leaveHold();
  runUntil([](FlightEvent) {return false;}, 10.0);
  EXPECT_NEAR(platform.v.position.x, 12.0, 0.3);
}

TEST_F(FlightTest, SlowClimbWarnsOnce)
{
  // 解鎖、offboard 之後爬不上去：20 s 後警告一次，一直不算起飛完成
  platform.stuck = true;
  EXPECT_FALSE(runUntil([](FlightEvent e) {return e == FlightEvent::TOOK_OFF;}, 30.0));
  EXPECT_EQ(flight->phase(), FlightPhase::GROUND);
  EXPECT_EQ(countLogs("還沒到"), 1);
}

TEST_F(FlightTest, UserTakeoverEntersOverrideAndResumesHere)
{
  // 起飛完成後被人切出 offboard（failsafe 0）：TAKEOVER 一次、OVERRIDE（node 層：PREEMPTED_BY_MANUAL、mode MANUAL）；
  // 期間被飛到 (6, 0, 2) 再切回 → RESUMED、警告高度差、待命點改成目前的水平位置＋巡檢高度（不飛回接管前的點）
  flight = std::make_unique<UavFlight>(*ctx, 5.0, 20.0, -1.0);
  ASSERT_TRUE(runUntil([](FlightEvent e) {return e == FlightEvent::TOOK_OFF;}, 15.0));
  platform.v.offboard = false;
  EXPECT_EQ(step(), FlightEvent::TAKEOVER);
  EXPECT_EQ(flight->phase(), FlightPhase::OVERRIDE);
  EXPECT_TRUE(flight->overrideByUser());
  EXPECT_STREQ(flight->overrideReason(), "PREEMPTED_BY_MANUAL");
  EXPECT_EQ(step(), FlightEvent::NONE);
  EXPECT_EQ(countLogs("被接管"), 1);

  platform.v.position = {6.0, 0.0, 2.0};
  platform.v.velocity = {};
  platform.v.offboard = true;
  EXPECT_EQ(step(), FlightEvent::RESUMED);
  EXPECT_EQ(flight->phase(), FlightPhase::AIRBORNE);
  EXPECT_EQ(countLogs("切回 offboard，高度"), 1);
  runUntil([](FlightEvent) {return false;}, 10.0);
  EXPECT_NEAR(platform.v.position.x, 6.0, 0.3);
  EXPECT_NEAR(platform.v.position.z, 5.0, 0.1);
}

TEST_F(FlightTest, RejoinAtAltitudeIsNotWarned)
{
  // 接管期間高度沒變：切回 offboard 只印一般訊息
  ASSERT_TRUE(runUntil([](FlightEvent e) {return e == FlightEvent::TOOK_OFF;}, 15.0));
  platform.v.offboard = false;
  step();
  platform.v.offboard = true;
  EXPECT_EQ(step(), FlightEvent::RESUMED);
  EXPECT_EQ(countLogs("切回 offboard，高度"), 0);
  EXPECT_EQ(countLogs("切回 offboard（高度"), 1);
}

TEST_F(FlightTest, Px4FailsafeIsNotTakeover)
{
  // PX4 自己的失效保護（failsafe 1，例如 setpoint 斷了 → AUTO_RTL）：FAILSAFE（PX4_FAILSAFE → STOPPED）；
  // 之後有人接手（user_took_over）→ 原因改成人接管；降落 → LANDED
  ASSERT_TRUE(runUntil([](FlightEvent e) {return e == FlightEvent::TOOK_OFF;}, 15.0));
  platform.v.offboard = false;
  platform.v.failsafe = true;
  EXPECT_EQ(step(), FlightEvent::FAILSAFE);
  EXPECT_EQ(flight->phase(), FlightPhase::OVERRIDE);
  EXPECT_STREQ(flight->overrideReason(), "PX4_FAILSAFE");
  EXPECT_EQ(countLogs("PX4 失效保護"), 1);

  platform.v.user_took_over = true;
  EXPECT_EQ(step(), FlightEvent::NONE);
  EXPECT_STREQ(flight->overrideReason(), "PREEMPTED_BY_MANUAL");

  platform.v.armed = false;
  platform.v.landed = true;
  EXPECT_EQ(step(), FlightEvent::LANDED);
  EXPECT_EQ(flight->phase(), FlightPhase::GROUND);
}

TEST_F(FlightTest, OwnReturnToLaunchIsNotOverride)
{
  // 自己的低電量返航（BT 停 offboard、要 RTL）：一直是 RTL，不當成被接管
  ASSERT_TRUE(runUntil([](FlightEvent e) {return e == FlightEvent::TOOK_OFF;}, 15.0));
  platform.v.battery = 19.0;
  EXPECT_EQ(step(), FlightEvent::BATTERY_RTL);
  EXPECT_FALSE(platform.v.offboard);
  EXPECT_FALSE(runUntil([](FlightEvent e) {return e != FlightEvent::NONE;}, 3.0));
  EXPECT_EQ(flight->phase(), FlightPhase::RTL);
  EXPECT_EQ(countLogs("被接管"), 0);
}

TEST(FailureReason, TakeoverIsPreemptedAndFailsafeIsStopped)
{
  // 被人接管照狗的 PREEMPTED_BY_MANUAL（不算失敗次數）；PX4 失效保護是載具停了
  EXPECT_EQ(task_manager::failureReason(false, "PREEMPTED_BY_MANUAL"), task_manager::reason::PREEMPTED);
  EXPECT_EQ(task_manager::failureReason(false, "PX4_FAILSAFE"), task_manager::reason::STOPPED);
}

TEST(Handover, AllActiveFollowersMustLock)
{
  // 2026-12-13（使用者定「全部」）：front、rear 都在等無人機；只有 rear 鎖定時不交接（舊規則是任一個就交接，front 晚 5 s 才看到）
  using uav_px4_bt::HandoverRole;
  using uav_px4_bt::handoverReady;
  HandoverRole front{false, true, false, false};
  HandoverRole rear{false, true, false, true};
  EXPECT_FALSE(handoverReady({front, rear}));
  front.locked = true;
  EXPECT_TRUE(handoverReady({front, rear}));
  // 已完成算已鎖定
  EXPECT_TRUE(handoverReady({HandoverRole{true, false, false, false}, rear}));
}

TEST(Handover, LostOrUnassignedFollowersAreNotWaitedFor)
{
  // 「不等」：失聯、沒有執行者（換人中、取消）的後一棒不算；「底線」：至少一個已鎖定，否則不放手
  using uav_px4_bt::HandoverRole;
  using uav_px4_bt::handoverReady;
  const HandoverRole locked{false, true, false, true};
  const HandoverRole lost{false, true, true, false};
  const HandoverRole unassigned{false, false, false, false};
  EXPECT_TRUE(handoverReady({locked, lost}));
  EXPECT_TRUE(handoverReady({locked, unassigned}));
  EXPECT_FALSE(handoverReady({lost, unassigned}));   // 底線：沒有人鎖定目標
  EXPECT_FALSE(handoverReady({}));                   // 沒有後一棒：照 duration_s 上限
}
