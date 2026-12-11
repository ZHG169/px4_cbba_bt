// uav_adapter 的步驟執行（UavStepExecutor，2026-11-26）：假平台上測 go_to、inspect、wait、return_to_dock、取消、取代、
// 自動起飛、降落後停在地上、EMERGENCY（低電量返航）、逾時、看到火只回報偵測；patrol、track（2026-11-27）；
// track 跟機上相機看到的人（2026-12-02，M3）；接手要對上監視器的位置、同一個 track 改版沿用追蹤狀態（M3 第 4 項）
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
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
  // inspect：飛到 location、懸停 duration_s；看到的火進 findings，也回報偵測（不建舊型任務、不轉向）；
  // 看得到就每 detection_period（0.5 s）送一次（event_manager 要持續的串流），看不到就停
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
  ASSERT_FALSE(seen.empty());
  EXPECT_EQ(seen[0].tag, 101u);
  EXPECT_TRUE(platform.created.empty());   // 不建舊型的地面任務
  run(3.0);                                // 還看得到：3 s 送 6 次左右（每 0.5 s）
  const auto more = exec->takeSightings();
  EXPECT_GE(more.size(), 5u);
  EXPECT_LE(more.size(), 7u);
  platform.fires.clear();                  // 看不到了：不再送
  run(2.0);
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

TEST_F(StepTest, LowBatteryFliesHomeAndLandsOnThePad)
{
  // 2026-12-09（itest m3_uav_fails：PX4 的 RTL 爬到 30 m、直線穿過禁飛區飛回去）：setOffboardReturn(true) → 步驟 E_LOW_BATTERY，
  // 自己維持巡檢高度飛回第一次起飛的位置上空（不叫 PX4 RTL）→ 降落 → 停在地上；落地後還是 EMERGENCY、新的步驟拒絕
  flight->setOffboardReturn(true);
  airborne();
  EXPECT_FALSE(exec->start(goTo(30.0, 0.0)).has_value());
  run(4.0);
  platform.v.battery = 10.0;
  const auto o = runUntilOutcome(2.0);
  ASSERT_TRUE(o.has_value());
  EXPECT_EQ(o->failure_code, "E_LOW_BATTERY");
  double max_z = 0.0;
  for (double s = 0.0; s < 120.0 && !(platform.v.landed && platform.land_requests > 0); s += 0.05) {
    step();
    max_z = std::max(max_z, platform.v.position.z);
  }
  EXPECT_EQ(platform.rtl_requests, 0);
  EXPECT_GE(platform.land_requests, 1);
  EXPECT_TRUE(platform.v.landed);
  EXPECT_NEAR(platform.v.position.x, 0.0, 0.6);   // 起降點（第一次起飛的位置）
  EXPECT_NEAR(platform.v.position.y, 0.0, 0.6);
  EXPECT_LT(max_z, 6.0);                          // 維持巡檢高度（5 m），不爬高
  const int arms = platform.arm_requests;
  run(5.0);
  EXPECT_EQ(exec->platformState(), PlatformState::EMERGENCY);
  EXPECT_EQ(exec->emergencyCode(), "E_LOW_BATTERY");
  EXPECT_EQ(platform.arm_requests, arms);         // 落地後不再起飛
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

TEST_F(StepTest, PatrolFliesWaypointsForLoops)
{
  // patrol：依序飛過 waypoints、走 loops 圈；每點到了就下一點；沒有 waypoints（area 沒換成座標）→ E_PRECONDITION
  airborne();
  StepGoal none;
  none.action = "patrol";
  ASSERT_TRUE(exec->start(none).has_value());
  StepGoal g;
  g.action = "patrol";
  g.waypoints = {{6.0, 0.0, 0.0}, {6.0, 6.0, 0.0}};
  g.params["loops"] = "2";
  EXPECT_FALSE(exec->start(g).has_value());
  bool far_corner = false;
  std::optional<StepOutcome> o;
  for (double s = 0.0; s < 120.0 && !o; s += 0.05) {
    step();
    far_corner = far_corner || (std::hypot(platform.v.position.x - 6.0, platform.v.position.y - 6.0) < 0.5);
    if (!outcomes.empty()) {
      o = outcomes.back();
    }
  }
  ASSERT_TRUE(o.has_value());
  EXPECT_EQ(o->status, StepStatus::SUCCEEDED) << o->detail;
  EXPECT_TRUE(far_corner);
  EXPECT_NEAR(platform.v.position.x, 6.0, 0.5);   // 第 2 圈的最後一點
  EXPECT_NEAR(platform.v.position.y, 6.0, 0.5);
}

TEST_F(StepTest, TrackFollowsMovingAgentThenLosesIt)
{
  // track 跟一台鄰機（object agent:51）：停在目標旁 distance_m、目標移動就跟著；鎖定後 duration_s 成功、findings 有 track。
  // 目標位置不再更新超過 track_lost_s → E_TARGET_LOST
  airborne();
  Vec3 dog{8.0, 0.0, 0.0};
  bool fresh = true;
  exec->setTargetProvider([&](std::uint16_t id) -> std::optional<Vec3> {
      if (id != 51 || !fresh) {
        return std::nullopt;
      }
      return dog;
    });
  StepGoal g;
  g.action = "track";
  g.object = "agent:51";
  g.target_agent = 51;
  g.params["duration_s"] = "6";
  g.params["distance_m"] = "2";
  EXPECT_FALSE(exec->start(g).has_value());
  for (double s = 0.0; s < 30.0 && outcomes.empty(); s += 0.05) {
    dog.y += 0.2 * 0.05;   // 狗以 0.2 m/s 往北走
    step();
  }
  ASSERT_FALSE(outcomes.empty());
  EXPECT_EQ(outcomes.back().status, StepStatus::SUCCEEDED) << outcomes.back().detail;
  EXPECT_NE(outcomes.back().findings_json.find("\"kind\":\"track\""), std::string::npos);
  EXPECT_NEAR(std::hypot(platform.v.position.x - dog.x, platform.v.position.y - dog.y), 2.0, 1.0);
  // 目標不見了（duration_s 拉長：無人機已經在目標旁、一開始就鎖定，6 s 會比「2 s ＋ 遺失判定 5 s」先到而成功）
  g.params["duration_s"] = "60";
  EXPECT_FALSE(exec->start(g).has_value());
  run(2.0);
  fresh = false;
  const auto lost = runUntilOutcome(10.0);
  ASSERT_TRUE(lost.has_value());
  EXPECT_EQ(lost->failure_code, "E_TARGET_LOST");
  // 沒有目標來源 → 拒絕
  StepGoal bad;
  bad.action = "track";
  bad.object = "person";
  EXPECT_EQ(exec->start(bad)->failure_code, "E_PRECONDITION");
}

TEST_F(StepTest, TrackFollowsOnboardSightingsOfAMovingPerson)
{
  // track 跟一個人（object person:trk_88、location = 事件位置）：機上相機看到 person 後改跟偵測的位置（人在走就跟著走），
  // 挑離事件位置最近的那個，不跟遠處另一個人；鎖定後 duration_s 成功、findings 帶機上 track_id。
  // 看到過之後偵測停了超過 track_lost_s → E_TARGET_LOST（一直沒看到時照舊跟 location，見上一個測試的 M1 行為）
  airborne();
  StepGoal g;
  g.action = "track";
  g.object = "person:trk_88";
  g.has_location = true;
  g.location = {10.0, 0.0, 0.0};
  g.params["duration_s"] = "6";
  g.params["distance_m"] = "3";
  EXPECT_FALSE(exec->start(g).has_value());
  EXPECT_FALSE(exec->trackedTarget().has_value());   // 還沒看到
  Vec3 person{11.0, 0.0, 0.0};
  const Vec3 other{40.0, 30.0, 0.0};                   // 遠處另一個人：不跟
  for (double s = 0.0; s < 40.0 && outcomes.empty(); s += 0.05) {
    person.y += 0.3 * 0.05;                            // 人以 0.3 m/s 往北走
    exec->addSighting("person", 7, person, platform.t);
    exec->addSighting("person", 9, other, platform.t);
    exec->addSighting("fire", 1, Vec3{0.0, 0.0, 0.0}, platform.t);   // 別的類別不影響
    step();
    if (const auto t = exec->trackedTarget()) {
      EXPECT_LT(std::hypot(t->position.x - person.x, t->position.y - person.y), 0.5);
      EXPECT_EQ(t->track_id, 7u);
    }
  }
  ASSERT_FALSE(outcomes.empty());
  EXPECT_EQ(outcomes.back().status, StepStatus::SUCCEEDED) << outcomes.back().detail;
  EXPECT_NE(outcomes.back().findings_json.find("\"onboard_track_id\":7"), std::string::npos)
    << outcomes.back().findings_json;
  EXPECT_NEAR(std::hypot(platform.v.position.x - person.x, platform.v.position.y - person.y), 3.0, 1.0);
  EXPECT_GT(person.y, 2.0);                            // 人確實走了一段，無人機跟過去

  // 看到過之後人不見了 → E_TARGET_LOST（新的一步：事件位置改成人現在的地方，閘道改版時就是這樣）
  g.params["duration_s"] = "60";
  g.location = person;
  EXPECT_FALSE(exec->start(g).has_value());
  for (double s = 0.0; s < 2.0; s += 0.05) {
    exec->addSighting("person", 7, person, platform.t);
    step();
  }
  const auto lost = runUntilOutcome(10.0);
  ASSERT_TRUE(lost.has_value());
  EXPECT_EQ(lost->failure_code, "E_TARGET_LOST");
}

TEST_F(StepTest, TrackHandoverNeedsUniqueMatchNearCameraPosition)
{
  // M3 第 4 項（2026-12-02）：交接鏈「監視器 → UAV」。location＝監視器看到的最新位置：
  // ① 參考位置附近兩個人、分不出來 → 不跟（log「分不出」），在參考位置上空等；
  // ② 另一個人走開、只剩一個 → 同一個機上編號連續 1 s 才接手（log「接手 trk_3」）；
  // ③ 同一個任務、同一步的 track 改版（監視器位置更新 2 m）→ 舊的 goal 結束，追蹤狀態沿用（照樣跟機上 7，不重新確認）；
  //    BT 先取消再送（3 s 內）也一樣，超過 3 s 才當成新的一步；
  // ④ 改版後的參考位置離正在跟的目標 > track_assoc_radius → 跟錯了，重新接手
  airborne();
  StepGoal g;
  g.task_id = 0x00C800010000002Aull;
  g.step_id = 1;
  g.action = "track";
  g.object = "person:trk_3";
  g.has_location = true;
  g.location = {10.0, 0.0, 0.0};
  g.params["duration_s"] = "90";
  EXPECT_FALSE(exec->start(g).has_value());
  Vec3 a{10.5, 0.0, 0.0};
  Vec3 b{11.0, 0.5, 0.0};
  auto see = [&](double seconds) {
      for (double s = 0.0; s < seconds; s += 0.05) {
        exec->addSighting("person", 7, a, platform.t);
        exec->addSighting("person", 8, b, platform.t);
        step();
      }
    };
  see(3.0);
  EXPECT_FALSE(exec->trackedTarget().has_value());   // ① 分不出來
  EXPECT_TRUE(std::any_of(platform.logs.begin(), platform.logs.end(),
    [](const std::string & l) {return l.find("分不出") != std::string::npos;}));
  b = {16.0, 0.0, 0.0};                                // ② 8 號走開（離參考位置 6 m > 4 m）
  see(0.6);
  EXPECT_FALSE(exec->trackedTarget().has_value());   // 還沒滿 1 s
  see(0.6);
  ASSERT_TRUE(exec->trackedTarget().has_value());
  EXPECT_EQ(exec->trackedTarget()->track_id, 7u);
  EXPECT_TRUE(std::any_of(platform.logs.begin(), platform.logs.end(),
    [](const std::string & l) {return l.find("接手 trk_3") != std::string::npos;}));

  // ③ 改版：參考位置移 2 m → 沿用（馬上還是跟 7，不用再確認 1 s）
  const std::size_t before = outcomes.size();
  g.location = {12.0, 0.0, 0.0};
  EXPECT_FALSE(exec->start(g).has_value());
  see(0.1);
  ASSERT_GT(outcomes.size(), before);
  EXPECT_EQ(outcomes[before].status, StepStatus::CANCELED);
  ASSERT_TRUE(exec->trackedTarget().has_value());
  EXPECT_EQ(exec->trackedTarget()->track_id, 7u);
  EXPECT_TRUE(exec->active());

  // ③b 實際的 BT 改版：哨兵先取消舊的 goal、馬上送新的（3 s 內）→ 一樣沿用
  exec->cancel("halt");
  see(0.2);
  g.location = {11.5, 0.0, 0.0};   // 8 號（16, 0）離它 4.5 m，在接手半徑外
  EXPECT_FALSE(exec->start(g).has_value());
  ASSERT_TRUE(exec->trackedTarget().has_value());
  EXPECT_EQ(exec->trackedTarget()->track_id, 7u);
  // 取消後超過 track_resume_s（3 s）才再送 → 當成新的一步，重新接手（要再確認 1 s）
  exec->cancel("halt");
  see(3.5);
  EXPECT_FALSE(exec->start(g).has_value());
  EXPECT_FALSE(exec->trackedTarget().has_value());
  see(1.2);
  ASSERT_TRUE(exec->trackedTarget().has_value());

  // ④ 改版：參考位置離正在跟的目標 20 m → 重新接手（a 不在新的參考位置附近 → 沒有目標）
  g.location = {30.0, 0.0, 0.0};
  EXPECT_FALSE(exec->start(g).has_value());
  EXPECT_FALSE(exec->trackedTarget().has_value());
  EXPECT_TRUE(std::any_of(platform.logs.begin(), platform.logs.end(),
    [](const std::string & l) {return l.find("跟錯了") != std::string::npos;}));
}
