// 無人機在骨架的樹外要做的飛行（2026-10-13，UAV_BT_GUIDE v2 §2：TakeOff 樹外、LandOrLoiter 是待命、電量返航）
//
//   起飛     PX4 起飛前檢查通過 → 先送 1 s 零速度 → 每秒要求 offboard＋解鎖 → 原地爬升到 altitude（誤差 takeoff_tolerance）
//            → AIRBORNE。node 層到這時才 tick 樹（px4_state_bridge 爬到 altitude − 0.5 m 才送 AUTO，cbba_node 才出價）
//   待命     佇列空、樹沒在跑：先原地懸停，return_home_delay 秒後飛回起飛點上空（返航點：第一次起飛的位置、altitude）。
//            待命點的高度一律是 altitude（2026-10-17：原本用當時的高度，起飛完成時離 altitude 還差 takeoff_tolerance 以內，
//            SITL 實測一直停在 4.71 m；做完任務、被接管後也會停在當時的高度）
//            待命（2026-10-13 使用者：任務做完要回到初始位置；負值 = 一直原地懸停）。影響範圍內有執行任務中的鄰機時讓路
//            （停在被推開的位置，鄰機離開後再繼續飛回去）。GUIDE §3 的 DefaultBehavior 不放進樹，樹跑完就結束、回報照骨架的流程
//            待命（含飛回起飛點）時也看火（2026-10-19，使用者：原本只有執行任務的 NavigateTo 看，回程清楚看到火也不理）：
//            看到新的火點（自己、別台都沒報過）→ 發布地面處置任務 → 飛到火點上空懸停監控到地面任務結束（task_closed）
//            或 fire_monitor_timeout → 回到待命（之後照常飛回起飛點）。監控中 CBBA 派了任務就去做任務（leaveHold 時結束監控）
//   返航     在空中、電量 ≤ min_battery → 停止 offboard、PX4 RTL（指令可能掉：每 2 s 再送，最多 3 次），之後一直是 RTL。
//            setOffboardReturn(true)（2026-12-09，uav_adapter）：不交給 PX4 的 RTL（會爬到 30 m、直線飛回、不管禁飛區），
//            自己維持巡檢高度飛回返航點上空（經過 moveTo：避碰、禁飛區繞行）→ PX4 原地降落 → 停在地上；掉了 offboard 才改用 PX4 RTL
//   不在空中 起飛完成後上鎖或降落 → 回到起飛（和備用 BT 的 TakeOff 一樣會重新起飛）
//   被接管   起飛完成後 offboard 掉了（不是自己的返航）→ OVERRIDE（2026-10-17，照機器狗端的平板接管）：
//            PX4 的 failsafe = 0（或失效保護中 user_took_over）＝ 人用遙控器／地面站切了模式 → TAKEOVER
//            （node 層把手上的任務以 PREEMPTED_BY_MANUAL 交還）；failsafe = 1 ＝ PX4 自己的失效保護（setpoint 斷了、
//            地理圍欄、PX4 的低電量）→ FAILSAFE（PX4_FAILSAFE，STOPPED）。2026-10-17 SITL 實測：commander mode auto:loiter
//            → user_intention 跟著變、failsafe 0；停掉 BT → nav_state AUTO_RTL、user_intention 仍是 OFFBOARD、failsafe 1。
//            OVERRIDE 期間不 tick 樹、mode 送 MANUAL（node 層），持續送「目前位置」的 setpoint（PX4 要有 offboard 訊號
//            才能切回）。切回 offboard → AIRBORNE（RESUMED，照狗：直接放行），待命點改成目前的水平位置、巡檢高度
//            （不飛回接管前的點），高度和 altitude 差超過 takeoff_tolerance 時警告
//   高度警告（2026-10-17，只印 log）：爬升 kClimbWarnSec 秒還沒到 altitude ± takeoff_tolerance：一直不算起飛完成、不 tick 樹
//
//   降落     （2026-11-26，uav_adapter 的 return_to_dock）land()：停止 offboard、PX4 原地降落 → LANDING → 落地（上鎖或 landed）
//            → GROUND，而且「停在地上」（setStayLanded）：不自動重新起飛，等 setStayLanded(false)（下一個要飛的步驟）才起飛
// 不依賴 ROS：透過 UavContext（UavPlatform）讀狀態、下命令，test_skeleton 用假平台測。
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "uav_px4_bt/bt_nodes.hpp"

namespace uav_px4_bt
{

// OVERRIDE：在空中，但不是 BT 在控制（被接管或 PX4 失效保護）
enum class FlightPhase { GROUND, AIRBORNE, RTL, OVERRIDE, LANDING };

// update() 這個 tick 發生的事（node 層據此結束任務、開始 tick 樹）
enum class FlightEvent { NONE, TOOK_OFF, LANDED, BATTERY_RTL, TAKEOVER, FAILSAFE, RESUMED };

class UavFlight
{
public:
  UavFlight(UavContext & ctx, double altitude, double min_battery, double return_home_delay = -1.0)
  : ctx_(ctx), altitude_(altitude), min_battery_(min_battery), return_home_delay_(return_home_delay) {}

  FlightPhase phase() const {return phase_;}
  const Vec3 & home() const {return home_;}
  double altitude() const {return altitude_;}
  // OVERRIDE 的原因：true = 人接管（PREEMPTED_BY_MANUAL），false = PX4 失效保護（PX4_FAILSAFE）
  bool overrideByUser() const {return override_user_;}
  const char * overrideReason() const {return override_user_ ? "PREEMPTED_BY_MANUAL" : "PX4_FAILSAFE";}

  // 降落（uav_adapter，2026-11-26）：在空中才有效；落地後停在地上，等 setStayLanded(false)
  bool land()
  {
    if (phase_ != FlightPhase::AIRBORNE) {
      return false;
    }
    ctx_.platform.log("降落：交給 PX4 原地降落，落地後停在地上");
    ctx_.platform.requestLand();
    phase_ = FlightPhase::LANDING;
    stay_landed_ = true;
    land_sent_ = 1;
    land_last_ = ctx_.platform.timeNow();
    land_z_ = ctx_.platform.vehicle().position.z;
    return true;
  }
  // 停在地上（不自動起飛）；false = 可以起飛（下一個 tick 開始起飛流程）
  void setStayLanded(bool stay)
  {
    if (stay_landed_ && !stay) {
      takeoff_start_ = -1.0;
    }
    stay_landed_ = stay;
  }
  bool stayLanded() const {return stay_landed_;}
  // 低電量返航自己飛（見開頭「返航」）；預設 false = PX4 RTL
  void setOffboardReturn(bool on) {offboard_return_ = on;}

  // 每個 tick 先呼叫：起飛中、返航中自己下命令；在空中時只檢查電量、是否還在空中
  FlightEvent update()
  {
    const VehicleState v = ctx_.platform.vehicle();
    const double now = ctx_.platform.timeNow();
    switch (phase_) {
      case FlightPhase::RTL:
        ctx_.setExec(ExecMode::FAULT, -1.0, nullptr);
        if (offboard_return_ && !rtl_px4_) {
          return updateOffboardReturn(v, now);
        }
        if (rtl_sent_ < 3 && now - rtl_last_ >= 2.0) {
          ctx_.platform.requestReturnToLaunch();
          ++rtl_sent_;
          rtl_last_ = now;
        }
        return FlightEvent::NONE;
      case FlightPhase::OVERRIDE:
        return updateOverride(v);
      case FlightPhase::LANDING:
        if (!v.armed || v.landed) {
          ctx_.platform.log("已降落，停在地上");
          ctx_.airborne = false;
          relaunch_ = true;   // 之後的起飛：PX4 停在 Land 模式，要先切 offboard 才能解鎖
          phase_ = FlightPhase::GROUND;
          takeoff_start_ = -1.0;
          return FlightEvent::LANDED;
        }
        if (now - land_last_ >= 2.0) {
          // 指令可能掉：2 s 內高度沒降 0.3 m 才再送（最多 3 次）；正在下降就不重送
          if (v.position.z > land_z_ - 0.3 && land_sent_ < 3) {
            ctx_.platform.requestLand();
            ++land_sent_;
          }
          land_last_ = now;
          land_z_ = v.position.z;
        }
        ctx_.setExec(ExecMode::NAVIGATING, -1.0, nullptr);
        return FlightEvent::NONE;
      case FlightPhase::AIRBORNE:
        if (!v.armed || v.landed) {
          return landed();
        }
        if (!v.offboard) {
          return enterOverride(v);
        }
        // 一旦觸發就不再恢復，電量讀數上下跳時不會來回切換
        if (v.battery >= 0.0 && v.battery <= min_battery_) {
          char b[96];
          std::snprintf(b, sizeof(b), "電量 %.1f %% ≤ %.1f %%：返航", v.battery, min_battery_);
          ctx_.platform.log(b);
          ctx_.battery_critical = true;
          ctx_.setExec(ExecMode::FAULT, -1.0, nullptr);
          phase_ = FlightPhase::RTL;
          rtl_last_ = now;
          rtl_px4_ = !offboard_return_ || !have_home_;
          rtl_landing_ = false;
          if (rtl_px4_) {
            ctx_.platform.stopOffboard();
            ctx_.platform.requestReturnToLaunch();
            rtl_sent_ = 1;
          } else {
            char h[96];
            std::snprintf(h, sizeof(h), "返航：維持 %.1f m 飛回起降點 (%.1f, %.1f) 上空再降落", altitude_, home_.x, home_.y);
            ctx_.platform.log(h);
          }
          return FlightEvent::BATTERY_RTL;
        }
        return FlightEvent::NONE;
      case FlightPhase::GROUND:
        break;
    }
    if (stay_landed_) {
      ctx_.setExec(ExecMode::IDLE, -1.0, nullptr);
      return FlightEvent::NONE;   // 降落後停在地上：不送 setpoint、不起飛
    }
    return takeOff(v, now) ? FlightEvent::TOOK_OFF : FlightEvent::NONE;
  }

  // 低電量自己返航（offboard_return_）：飛回返航點上空 → 原地降落 → 落地停在地上（phase 回到 GROUND，battery_critical 留著，
  // adapter 的平台狀態照舊是 EMERGENCY、不再起飛）
  FlightEvent updateOffboardReturn(const VehicleState & v, double now)
  {
    if (!rtl_landing_ && !v.offboard && v.armed && !v.landed) {
      // 被接管或 PX4 失效保護：交給 PX4 的 RTL
      ctx_.platform.log("返航：offboard 掉了，改用 PX4 RTL");
      ctx_.platform.requestReturnToLaunch();
      rtl_px4_ = true;
      rtl_sent_ = 1;
      rtl_last_ = now;
      return FlightEvent::NONE;
    }
    if (rtl_landing_ && (!v.armed || v.landed)) {
      ctx_.platform.log("返航：已降落在起降點，停在地上（電量不足，不再起飛）");
      ctx_.airborne = false;
      relaunch_ = true;
      stay_landed_ = true;
      phase_ = FlightPhase::GROUND;
      takeoff_start_ = -1.0;
      return FlightEvent::LANDED;
    }
    if (!rtl_landing_) {
      const Vec3 above{home_.x, home_.y, altitude_};
      ctx_.moveTo(above);
      if (std::hypot(v.position.x - home_.x, v.position.y - home_.y) < ctx_.config.reach_tolerance &&
        std::fabs(v.velocity.x) + std::fabs(v.velocity.y) < 0.3)
      {
        ctx_.platform.log("返航：到起降點上空，降落");
        ctx_.platform.requestLand();
        rtl_landing_ = true;
        land_sent_ = 1;
        land_last_ = now;
        land_z_ = v.position.z;
      }
      return FlightEvent::NONE;
    }
    if (now - land_last_ >= 2.0) {   // 同 LANDING：沒在下降才重送
      if (v.position.z > land_z_ - 0.3 && land_sent_ < 3) {
        ctx_.platform.requestLand();
        ++land_sent_;
      }
      land_last_ = now;
      land_z_ = v.position.z;
    }
    return FlightEvent::NONE;
  }

  // 待命時看火的設定（node 層給 fire_task.monitor_timeout）；tag = 0 不看
  void setIdleFireWatch(unsigned tag, double monitor_timeout)
  {
    fire_tag_ = tag;
    fire_timeout_ = monitor_timeout;
  }
  bool monitoringFire() const {return fire_phase_ != FirePhase::NONE;}

  // 待命：原地懸停，return_home_delay 秒後飛回返航點上空；讓路給執行任務中的鄰機。樹跑完後的第一次從那時的位置開始
  void loiter()
  {
    const VehicleState v = ctx_.platform.vehicle();
    const double now = ctx_.platform.timeNow();
    if (idleFire(now)) {
      return;
    }
    if (!hold_valid_) {
      hold_ = atAltitude(v.position);
      hold_valid_ = true;
      idle_since_ = now;
      homing_ = false;
    }
    if (!homing_ && have_home_ && return_home_delay_ >= 0.0 && now - idle_since_ >= return_home_delay_ &&
      norm(home_ - v.position) > ctx_.config.reach_tolerance)
    {
      homing_ = true;
      char b[96];
      std::snprintf(b, sizeof(b), "待命：飛回起飛點上空 (%.1f, %.1f, %.1f)", home_.x, home_.y, home_.z);
      ctx_.platform.log(b);
    }
    // 執行中的鄰機很近時停在被推開的位置（不拉回原本的待命點、不繼續飛回起飛點）。範圍用 kYieldStopFactor × yield_radius，
    // 不用 CBF 的 influence_radius：itest demo 把它設成 12 m（--speed 3 時 CBF 需要的作用距離），待命的那台離執行中的
    // 鄰機 10 m 就停下、等對方做完才走（2026-10-19 SITL：uav2 回起飛點途中停 12 s）。遠一點的照常飛，由 CBF 繞開
    // 飛回起飛點的路上不停（2026-10-20，使用者：讓路時停頓、要能順利轉彎）：交給 CBF 往右繞過執行中的鄰機。
    // cbba_overrun 的 SITL：uav2 回程經過 uav1 在做的 R4、G1，對方懸停或往前飛離，uav2 還是停了兩次各約 2 s。
    // 停在被推開的位置只用在原地待命（還沒出發，或已經回到起飛點附近），免得把自己拉回對方工作的位置
    const bool en_route = homing_ &&
      std::hypot(home_.x - v.position.x, home_.y - v.position.y) > ctx_.config.cbf.yield_radius;
    bool yield = false;
    for (const Neighbor & n : en_route ? std::vector<Neighbor>{} : ctx_.platform.neighbors()) {
      const double d = std::hypot(n.position.x - v.position.x, n.position.y - v.position.y);
      yield = yield || (n.busy && d < kYieldStopFactor * ctx_.config.cbf.yield_radius);
    }
    if (yield) {
      hold_ = atAltitude(v.position);
      if (!yielding_) {
        ctx_.platform.log("待命中：讓路給執行任務的鄰機");
      }
    } else if (homing_) {
      hold_ = home_;
    }
    yielding_ = yield;
    ctx_.moveTo(hold_, true);
    ctx_.setExec(ExecMode::IDLE, -1.0, nullptr);
  }

  // 樹開始跑時呼叫：下次待命從那時的位置開始，不飛回舊的待命點；待命時的火點監控結束（去做 CBBA 派的任務）
  void leaveHold()
  {
    hold_valid_ = false;
    if (fire_phase_ != FirePhase::NONE) {
      ctx_.platform.log("收到任務：停止監控火點，地面處置任務 " + hexId(fire_task_) + " 照常由狗處理");
      fire_phase_ = FirePhase::NONE;
    }
  }

private:
  enum class FirePhase { NONE, TO_FIRE, MONITOR };

  static std::string hexId(TaskId id) {return taskHex(id);}

  // 待命時看到新火點 → 發布地面處置任務、飛到火點上空監控（參數照 NavigateTo 的預設：confidence 0.85、5 張、0.5 s 內）。
  // 回傳 true = 這個 tick 由火點監控控制（不做一般的待命）
  bool idleFire(double now)
  {
    if (fire_phase_ == FirePhase::NONE) {
      if (fire_tag_ == 0) {
        return false;
      }
      const auto f = ctx_.newFire(fire_tag_, 0.85, 5, 0.5);
      if (!f) {
        return false;
      }
      fire_task_ = ctx_.reportFire(f->position);
      fire_goal_ = atAltitude(f->position);
      fire_phase_ = FirePhase::TO_FIRE;
      char b[200];
      std::snprintf(b, sizeof(b), "待命中發現火警 tag %u（confidence %.2f）在 (%.1f, %.1f)：發布地面處置任務、飛到火點上空監控",
        fire_tag_, f->confidence, f->position.x, f->position.y);
      ctx_.platform.log(b);
    }
    const double d = ctx_.moveTo(fire_goal_);
    if (fire_phase_ == FirePhase::TO_FIRE) {
      ctx_.setExec(ExecMode::EXECUTING, d / std::max(ctx_.config.cbf.max_speed, 0.1) + std::max(fire_timeout_, 0.0),
        nullptr);
      if (d >= ctx_.config.reach_tolerance) {
        return true;
      }
      fire_phase_ = FirePhase::MONITOR;
      fire_monitor_start_ = now;
      char b[160];
      std::snprintf(b, sizeof(b), "在火點上空懸停監控，等地面處置任務 %s 結束（最多 %.0f s）",
        hexId(fire_task_).c_str(), fire_timeout_);
      ctx_.platform.log(b);
    }
    const double waited = now - fire_monitor_start_;
    ctx_.setExec(ExecMode::EXECUTING, std::max(fire_timeout_ - waited, 0.0), nullptr);
    char b[160];
    if (ctx_.platform.taskClosed(fire_task_)) {
      std::snprintf(b, sizeof(b), "地面處置任務 %s 結束（%.1f s），回到待命", hexId(fire_task_).c_str(), waited);
    } else if (waited >= fire_timeout_) {
      std::snprintf(b, sizeof(b), "等了 %.0f s，地面處置任務 %s 還沒結束，回到待命", fire_timeout_,
        hexId(fire_task_).c_str());
    } else {
      return true;
    }
    ctx_.platform.log(b);
    fire_phase_ = FirePhase::NONE;
    hold_valid_ = false;   // 從火點上空重新開始待命（return_home_delay 後飛回起飛點）
    return true;
  }

  Vec3 atAltitude(const Vec3 & p) const {return {p.x, p.y, altitude_};}

  FlightEvent landed()
  {
    ctx_.platform.log("已經不在空中（上鎖或降落）：重新起飛");
    ctx_.airborne = false;
    phase_ = FlightPhase::GROUND;
    takeoff_start_ = -1.0;
    return FlightEvent::LANDED;
  }

  static bool byUser(const VehicleState & v) {return !v.failsafe || v.user_took_over;}

  FlightEvent enterOverride(const VehicleState & v)
  {
    phase_ = FlightPhase::OVERRIDE;
    override_user_ = byUser(v);
    char b[256];
    std::snprintf(b, sizeof(b), override_user_ ?
      "警告：被接管（不是 offboard，failsafe 0），高度 %.2f m：交還手上的任務（PREEMPTED_BY_MANUAL）、mode MANUAL，"
      "切回 offboard 才接任務" :
      "警告：PX4 失效保護（不是 offboard，failsafe 1），高度 %.2f m：交還手上的任務（PX4_FAILSAFE）、mode MANUAL",
      v.position.z);
    ctx_.platform.log(b);
    ctx_.setExec(ExecMode::FAULT, -1.0, nullptr);
    holdHere(v);
    return override_user_ ? FlightEvent::TAKEOVER : FlightEvent::FAILSAFE;
  }

  FlightEvent updateOverride(const VehicleState & v)
  {
    if (!v.armed || v.landed) {
      return landed();
    }
    if (v.offboard) {
      phase_ = FlightPhase::AIRBORNE;
      hold_valid_ = false;   // 待命點改成目前的水平位置（巡檢高度）：接管期間被飛到別處，不要飛回接管前的點
      ctx_.resetMotion();
      char b[256];
      const double dz = v.position.z - altitude_;
      if (std::fabs(dz) >= ctx_.config.takeoff_tolerance) {
        std::snprintf(b, sizeof(b), "警告：切回 offboard，高度 %.2f m 和巡檢高度 %.1f m 差 %+.2f m："
          "不重新起飛，從目前的水平位置接回、回到巡檢高度、mode AUTO", v.position.z, altitude_, dz);
      } else {
        std::snprintf(b, sizeof(b), "切回 offboard（高度 %.2f m）：從目前位置接回、mode AUTO", v.position.z);
      }
      ctx_.platform.log(b);
      return FlightEvent::RESUMED;
    }
    // 失效保護中人接手、或人放手後 PX4 失效保護：只改原因（之後收到的任務用它交還）；手上的任務進來時已經交還
    const bool user = byUser(v);
    if (user != override_user_) {
      override_user_ = user;
      ctx_.platform.log(user ? "被接管中：人接手（failsafe 0 或 user_took_over）" : "被接管中：PX4 失效保護（failsafe 1）");
    }
    ctx_.setExec(ExecMode::FAULT, -1.0, nullptr);
    holdHere(v);
    return FlightEvent::NONE;
  }

  // PX4 要一直收到 offboard 的 setpoint 才能切回 offboard；送目前位置，切回時從這裡開始、不會往接管前的點衝
  void holdHere(const VehicleState & v) {ctx_.platform.setSetpoint(v.position, {});}

  bool takeOff(const VehicleState & v, double now)
  {
    ctx_.setExec(ExecMode::IDLE, -1.0, nullptr);
    if (takeoff_start_ < 0.0) {
      takeoff_start_ = now;
      last_request_ = -1e9;
      ready_warned_ = false;
      have_climb_xy_ = false;
      climb_warned_ = false;
    }
    if (!v.valid || !v.ready) {
      ctx_.platform.setVelocity({});
      // 自己降落之後再起飛（2026-11-26 SITL）：PX4 停在 Land 模式，Land 模式不能解鎖、起飛前檢查一直不過 →
      // 先送 setpoint、切 offboard 模式（不解鎖），檢查通過後照常解鎖。開機的第一次起飛不做（還沒準備好就是真的還沒好）
      if (v.valid && relaunch_ && !v.armed && now - takeoff_start_ >= 1.0 && now - last_request_ >= 1.0) {
        ctx_.platform.requestOffboardMode();
        last_request_ = now;
      }
      if (!ready_warned_ && now - takeoff_start_ >= 5.0) {
        ready_warned_ = true;
        ctx_.platform.log(std::string("警告：等 PX4 起飛前檢查 5 s 還沒過（") + (v.valid ? "位置有效" : "還沒有有效的位置") +
          (relaunch_ ? "；降落後重新起飛，已要求切 offboard 模式" : "") + "）");
      }
      return false;
    }
    if (!(v.armed && v.offboard)) {
      // PX4 要先收到 setpoint 才能切 offboard：先送 1 s 的零速度，再每秒要求一次 offboard＋解鎖
      ctx_.platform.setVelocity({});
      if (now - takeoff_start_ >= 1.0 && now - last_request_ >= 1.0) {
        ctx_.platform.requestOffboardAndArm();
        last_request_ = now;
      }
      return false;
    }
    if (!have_climb_xy_) {
      climb_xy_ = v.position;
      have_climb_xy_ = true;
      climb_start_ = now;
      char b[64];
      std::snprintf(b, sizeof(b), "解鎖、offboard：爬升到 %.1f m", altitude_);
      ctx_.platform.log(b);
    }
    ctx_.moveTo({climb_xy_.x, climb_xy_.y, altitude_}, true);   // 起飛也算待命：旁邊一起爬升的不提早互推
    if (std::fabs(v.position.z - altitude_) >= ctx_.config.takeoff_tolerance) {
      if (!climb_warned_ && now - climb_start_ >= kClimbWarnSec) {
        climb_warned_ = true;
        char w[256];
        std::snprintf(w, sizeof(w), "警告：爬升 %.0f s 還沒到 %.1f m（現在 %.2f m，誤差 %.1f m 內才算起飛完成）："
          "不 tick 樹", kClimbWarnSec, altitude_, v.position.z, ctx_.config.takeoff_tolerance);
        ctx_.platform.log(w);
      }
      return false;
    }
    char b[64];
    std::snprintf(b, sizeof(b), "到達 %.1f m，等待指派", altitude_);
    ctx_.platform.log(b);
    if (!have_home_) {
      home_ = {climb_xy_.x, climb_xy_.y, altitude_};   // 返航點：第一次起飛的位置
      ctx_.home = home_;                                // 進場限速用（2026-12-09）
      ctx_.have_home = true;
      have_home_ = true;
    }
    ctx_.airborne = true;
    relaunch_ = false;
    phase_ = FlightPhase::AIRBORNE;
    hold_valid_ = false;
    return true;
  }

  static constexpr double kClimbWarnSec = 20.0;   // 5 m 的巡檢高度正常幾秒就到
  static constexpr double kYieldStopFactor = 2.0; // 待命時停下讓路的範圍 = 這個 × cbf.yield_radius

  UavContext & ctx_;
  double altitude_;
  double min_battery_;
  double return_home_delay_;
  FlightPhase phase_{FlightPhase::GROUND};

  double takeoff_start_{-1.0};
  double last_request_{-1e9};
  bool have_climb_xy_{false};
  Vec3 climb_xy_;
  double climb_start_{0.0};
  bool climb_warned_{false};
  bool override_user_{true};

  unsigned fire_tag_{101};
  double fire_timeout_{120.0};
  FirePhase fire_phase_{FirePhase::NONE};
  Vec3 fire_goal_;
  TaskId fire_task_{0};
  double fire_monitor_start_{0.0};

  int rtl_sent_{0};
  double rtl_last_{0.0};
  bool offboard_return_{false};   // 低電量自己飛回去（2026-12-09）
  bool rtl_px4_{true};            // 這次返航交給 PX4 的 RTL
  bool rtl_landing_{false};       // 自己返航：已經在降落
  bool stay_landed_{false};
  int land_sent_{0};
  double land_last_{0.0};
  double land_z_{0.0};
  bool relaunch_{false};       // 自己降落過（land()），下次起飛要先切 offboard 模式
  bool ready_warned_{false};

  bool hold_valid_{false};
  bool yielding_{false};
  Vec3 hold_;
  double idle_since_{0.0};
  bool homing_{false};
  bool have_home_{false};
  Vec3 home_;
};

}  // namespace uav_px4_bt
