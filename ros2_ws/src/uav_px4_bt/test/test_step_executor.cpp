// uav_adapter 的步驟執行（UavStepExecutor，2026-11-26）：假平台上測 go_to、inspect、wait、return_to_dock、取消、取代、
// 自動起飛、降落後停在地上、EMERGENCY（低電量返航）、逾時、看到火只回報偵測
#include <gtest/gtest.h>

#include <algorithm>
#include <memory>
#include <optional>
#include <string>

#include "fake_platform.hpp"
#include "uav_px4_bt/step_executor.hpp"

using namespace uav_px4_bt;
using uav_px4_bt::test::FakePlatform;

namespace
{
class StepTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    platform.v.valid = true;
    platform.v.ready = true;
    platform.v.battery = 90.0;
    platform.v.position = {0, 0, 0};
    ctx = std::make_unique<UavContext>(platform, UavContextConfig{});
    flight = std::make_unique<UavFlight>(*ctx, 5.0, 20.0, -1.0);
    StepConfig sc;
    sc.inspect_duration = 2.0;
    sc.wait_duration = 2.0;
    exec = std::make_unique<UavStepExecutor>(*ctx, *flight, sc);
  }

  void step()
  {
    platform.velocity_cmd = {};
    for (auto & f : platform.fires) {
      f.received = platform.t;   // 偵測器一直看得到
    }
    exec->tick(flight->update());
    platform.advance(0.05);
    if (auto o = exec->takeOutcome()) {
      outcomes.push_back(*o);
    }
  }

  // 跑到有結果（或 seconds 秒）；回傳最後一個結果
  std::optional<StepOutcome> runUntilOutcome(double seconds)
  {
    const std::size_t before = outcomes.size();
    for (double s = 0.0; s < seconds; s += 0.05) {
      step();
      if (outcomes.size() > before) {
        return outcomes.back();
      }
    }
    return std::nullopt;
  }

  void run(double seconds)
  {
    for (double s = 0.0; s < seconds; s += 0.05) {
      step();
    }
  }

  void airborne()
  {
    for (double s = 0.0; s < 20.0 && flight->phase() != FlightPhase::AIRBORNE; s += 0.05) {
      step();
    }
    ASSERT_EQ(flight->phase(), FlightPhase::AIRBORNE);
  }

  static StepGoal goTo(double x, double y)
  {
    StepGoal g;
    g.action = "go_to";
    g.has_location = true;
    g.location = {x, y, 0.0};
    return g;
  }

  FakePlatform platform;
  std::unique_ptr<UavContext> ctx;
  std::unique_ptr<UavFlight> flight;
  std::unique_ptr<UavStepExecutor> exec;
  std::vector<StepOutcome> outcomes;
};
}  // namespace

TEST_F(StepTest, GoToTakesOffAutomaticallyFromGround)
{
  // 停在地上（takeoff_on_start false）→ go_to 自動起飛（平台內部步驟）→ 飛到目標上空巡檢高度 → 成功
  flight->setStayLanded(true);
  run(3.0);
  EXPECT_EQ(platform.arm_requests, 0);
  EXPECT_EQ(exec->platformState(), PlatformState::LANDED);
  EXPECT_FALSE(exec->start(goTo(10.0, 0.0)).has_value());
  const auto o = runUntilOutcome(60.0);
  ASSERT_TRUE(o.has_value());
  EXPECT_EQ(o->status, StepStatus::SUCCEEDED) << o->detail;
  EXPECT_NEAR(platform.v.position.x, 10.0, ctx->config.reach_tolerance);
  EXPECT_NEAR(platform.v.position.z, 5.0, 1.0);
  EXPECT_EQ(exec->platformState(), PlatformState::AIRBORNE);
  // altitude_m 改高度
  StepGoal high = goTo(10.0, 5.0);
  high.params["altitude_m"] = "8";
  EXPECT_FALSE(exec->start(high).has_value());
  ASSERT_TRUE(runUntilOutcome(60.0).has_value());
  EXPECT_EQ(outcomes.back().status, StepStatus::SUCCEEDED);
  EXPECT_NEAR(platform.v.position.z, 8.0, 1.0);
}

TEST_F(StepTest, InspectHoversAndOnlyReportsFire)
{
  // inspect：飛到 location、懸停 duration_s；看到的火進 findings，也回報一次偵測（不建舊型任務、不轉向）；
  // 同一個火之後再看到不重複回報
  airborne();
  FireObservation f;
  f.tag_id = 101;
  f.confidence = 0.95;
  f.frames = 10;
  f.position = {10.5, 0.0, 0.0};
  platform.fires.push_back(f);
  StepGoal g;
  g.action = "inspect";
  g.has_location = true;
  g.location = {10.0, 0.0, 0.0};
  g.params["duration_s"] = "3";
  EXPECT_FALSE(exec->start(g).has_value());
  const auto o = runUntilOutcome(60.0);
  ASSERT_TRUE(o.has_value());
  EXPECT_EQ(o->status, StepStatus::SUCCEEDED) << o->detail;
  EXPECT_NE(o->findings_json.find("\"kind\":\"fire\""), std::string::npos) << o->findings_json;
  const auto seen = exec->takeSightings();
  ASSERT_EQ(seen.size(), 1u);
  EXPECT_EQ(seen[0].tag, 101u);
  EXPECT_TRUE(platform.created.empty());   // 不建舊型的地面任務
  run(3.0);
  EXPECT_TRUE(exec->takeSightings().empty());
  // inspect 的 mode 只有 rgb
  g.params["mode"] = "thermal";
  const auto bad = exec->start(g);
  ASSERT_TRUE(bad.has_value());
  EXPECT_EQ(bad->failure_code, "E_PRECONDITION");
}

TEST_F(StepTest, WaitCancelAndReplace)
{
  // wait 可以取消（CANCELED）；執行中又來新的 goal：舊的 CANCELED（被新的 goal 取代）、做新的
  airborne();
  StepGoal w;
  w.action = "wait";
  w.params["duration_s"] = "30";
  EXPECT_FALSE(exec->start(w).has_value());
  run(1.0);
  exec->cancel("BT halt");
  run(0.1);
  ASSERT_FALSE(outcomes.empty());
  EXPECT_EQ(outcomes.back().status, StepStatus::CANCELED);
  EXPECT_FALSE(exec->active());
  EXPECT_FALSE(exec->start(w).has_value());
  run(1.0);
  EXPECT_FALSE(exec->start(goTo(5.0, 0.0)).has_value());
  const auto replaced = exec->takeOutcome();
  ASSERT_TRUE(replaced.has_value());
  EXPECT_EQ(replaced->status, StepStatus::CANCELED);
  EXPECT_NE(replaced->detail.find("取代"), std::string::npos);
  const auto o = runUntilOutcome(60.0);
  ASSERT_TRUE(o.has_value());
  EXPECT_EQ(o->status, StepStatus::SUCCEEDED);
  // 短的 wait 會自己結束
  w.params["duration_s"] = "1";
  EXPECT_FALSE(exec->start(w).has_value());
  const auto done = runUntilOutcome(5.0);
  ASSERT_TRUE(done.has_value());
  EXPECT_EQ(done->status, StepStatus::SUCCEEDED);
}

TEST_F(StepTest, ReturnToDockLandsAndStaysThenTakesOffAgain)
{
  // return_to_dock：飛回第一次起飛的位置上空 → 降落 → 成功、停在地上（不自動重新起飛）；下一個 go_to 自動起飛。
  // 落地後 PX4 停在 Land 模式、起飛前檢查不過（2026-11-26 SITL）：先切 offboard 模式，檢查過了才解鎖
  airborne();
  EXPECT_FALSE(exec->start(goTo(8.0, 4.0)).has_value());
  ASSERT_TRUE(runUntilOutcome(60.0).has_value());
  StepGoal dock;
  dock.action = "return_to_dock";
  EXPECT_FALSE(exec->start(dock).has_value());
  const auto o = runUntilOutcome(80.0);
  ASSERT_TRUE(o.has_value());
  EXPECT_EQ(o->status, StepStatus::SUCCEEDED) << o->detail;
  EXPECT_EQ(platform.land_requests, 1);
  EXPECT_NEAR(platform.v.position.x, 0.0, 0.6);
  EXPECT_NEAR(platform.v.position.y, 0.0, 0.6);
  EXPECT_LT(platform.v.position.z, 0.1);
  EXPECT_EQ(exec->platformState(), PlatformState::LANDED);
  const int arms = platform.arm_requests;
  run(5.0);
  EXPECT_EQ(platform.arm_requests, arms);   // 停在地上
  // 已經在地上再 return_to_dock：直接成功
  EXPECT_FALSE(exec->start(dock).has_value());
  ASSERT_TRUE(runUntilOutcome(2.0).has_value());
  EXPECT_EQ(outcomes.back().status, StepStatus::SUCCEEDED);
  // 再飛：PX4 在 Land 模式，起飛前檢查不過（假平台收到 requestOffboardMode 才變 ready）
  platform.v.ready = false;
  EXPECT_FALSE(exec->start(goTo(3.0, 0.0)).has_value());
  const auto again = runUntilOutcome(60.0);
  ASSERT_TRUE(again.has_value());
  EXPECT_EQ(again->status, StepStatus::SUCCEEDED) << again->detail;
  EXPECT_GT(platform.arm_requests, arms);
  EXPECT_GE(platform.mode_requests, 1);
}

TEST_F(StepTest, RejectsAndEmergency)
{
  // 還不支援的動作、go_to 沒有 location、參數不是正數 → E_PRECONDITION；
  // 執行中低電量 → PX4 返航 → 步驟 E_LOW_BATTERY；EMERGENCY 時新的步驟拒絕
  airborne();
  EXPECT_EQ(exec->emergencyCode(), "");
  StepGoal p;
  p.action = "patrol";
  ASSERT_TRUE(exec->start(p).has_value());
  EXPECT_EQ(exec->start(p)->failure_code, "E_PRECONDITION");
  StepGoal noloc;
  noloc.action = "go_to";
  EXPECT_EQ(exec->start(noloc)->failure_code, "E_PRECONDITION");
  StepGoal neg = goTo(5.0, 0.0);
  neg.params["altitude_m"] = "-3";
  EXPECT_EQ(exec->start(neg)->failure_code, "E_PRECONDITION");
  EXPECT_FALSE(exec->start(goTo(30.0, 0.0)).has_value());
  run(1.0);
  platform.v.battery = 10.0;
  const auto o = runUntilOutcome(2.0);
  ASSERT_TRUE(o.has_value());
  EXPECT_EQ(o->status, StepStatus::FAILED);
  EXPECT_EQ(o->failure_code, "E_LOW_BATTERY");
  EXPECT_EQ(exec->platformState(), PlatformState::EMERGENCY);
  EXPECT_EQ(exec->emergencyCode(), "E_LOW_BATTERY");   // /<ns>/platform_state 的原因
  EXPECT_FALSE(exec->emergencyDetail().empty());
  const auto rej = exec->start(goTo(1.0, 0.0));
  ASSERT_TRUE(rej.has_value());
  EXPECT_EQ(rej->failure_code, "E_LOW_BATTERY");
}

TEST_F(StepTest, TimeoutFails)
{
  // goal 給了 timeout_s，太短飛不到 → TIMEOUT（E_TIMEOUT）
  airborne();
  StepGoal g = goTo(40.0, 0.0);
  g.timeout_s = 1.0;
  EXPECT_FALSE(exec->start(g).has_value());
  const auto o = runUntilOutcome(5.0);
  ASSERT_TRUE(o.has_value());
  EXPECT_EQ(o->status, StepStatus::TIMEOUT);
  EXPECT_EQ(o->failure_code, "E_TIMEOUT");
}
