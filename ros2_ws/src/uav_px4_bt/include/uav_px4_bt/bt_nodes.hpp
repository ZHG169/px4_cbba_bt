// 無人機的飛行共用狀態 UavContext（uav_adapter 用：UavFlight、UavStepExecutor）。
// 檔名沿用 2026-10-09 的備用 BT（uav_bt_node、trees/main_uav_tree.xml）；備用 BT 2026-11-26 刪掉（只會舊型任務，
// 而且和 uav_adapter 搶著送 PX4 的 setpoint），這裡只留它和正式 BT 共用的飛行部分。
//
// 所有移動都經過 UavContext::moveTo：避碰（avoidance.hpp：預測衝突 → 路權 → VO 繞行 → CBF 保底，2026-10-24）→
// 運動平滑層（加速度上限、剎車曲線）→ 位置＋速度前饋的 setpoint 給 PX4。懸停時也會閃避飛過來的鄰機。
#pragma once

#include <cstdint>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "uav_px4_bt/avoidance.hpp"
#include "uav_px4_bt/cbf.hpp"
#include "uav_px4_bt/grid_router.hpp"
#include "uav_px4_bt/motion.hpp"
#include "uav_px4_bt/nofly.hpp"
#include "uav_px4_bt/uav_platform.hpp"

namespace uav_px4_bt
{

struct UavContextConfig
{
  CbfParams cbf;
  MotionParams motion;
  double reach_tolerance{0.5};        // 到達任務點的距離
  double takeoff_tolerance{0.3};      // 爬升到 altitude 的誤差
  double fly_timeout_margin{30.0};
  bool fly_timeout_abort{true};       // false：逾時只印警告、繼續飛（調 CBF 時用；2026-10-14）
  double fire_task_value{100.0};      // ReportFireEvent 建立的地面任務（介面規格的火警預設）
  double fire_task_duration{20.0};
  double fire_task_deadline{120.0};
  double fire_dedup_radius{3.0};      // 同一個火點：離已回報的火點這麼近（公尺，水平）就不再建立任務
  bool fire_divert_on_sight{false};   // 路過發現火警時，自己放下手上的任務、改去火點懸停監控（預設不要）
  double fire_monitor_value{100.0};   // 改去懸停時建立的火點監控任務（AIR_RECON）：價值、在火點上空停留多久
  double fire_monitor_sec{20.0};
};

// 飛行共用的狀態（uav_adapter 一份）
class UavContext
{
public:
  UavContext(UavPlatform & platform, const UavContextConfig & config)
  : platform(platform), config(config), motion_(config.motion)
  {
    // 二階 CBF 的加速度上限＝平滑層的（不一樣時平滑層會改掉 CBF 的結果）
    this->config.cbf.accel_max = config.motion.max_accel;
  }

  // 往 goal 飛（避碰），回傳現在離 goal 的距離。
  // 路權（avoidance.hpp）：執行中 = 目前的 ExecMode 是 NAVIGATING／EXECUTING（和位置廣播的 busy 同一個來源）；
  // 任務中懸停 = 執行中而且已經到 goal（水平 < kTaskHoverRadius）——BT 正在任務點停留、辨識或監控，不是看速度猜
  // yield_to_busy：2026-10-24 起不用（待命讓執行中的由路權決定），留著參數讓呼叫的地方不用改
  // 禁飛區（2026-12-08，nofly.hpp）：goal 在禁飛區裡 → 改成禁飛區外最近的點（回傳的距離是到那個點）；直線穿過禁飛區 →
  // 先飛繞行的角落。避碰、運動平滑層都照繞行的點算
  double moveTo(const Vec3 & goal, bool yield_to_busy = false);
  // goal 改到禁飛區外之後的點（到達判斷要用它，不然目標在禁飛區裡時永遠到不了）
  Vec3 reachable(const Vec3 & goal) const {return nofly.clamp(goal);}
  // 運動平滑層從目前位置重新開始（被接管後切回 offboard：參考位置不要停在接管前的點）
  void resetMotion() {motion_.reset();}
  void setExec(ExecMode mode, double remaining, const AssignedTask * active);
  bool reported(const AssignedTask & t) const {return reported_.count({t.task_id, t.version}) > 0;}
  void markReported(const AssignedTask & t) {reported_.insert({t.task_id, t.version});}

  UavPlatform & platform;
  UavContextConfig config;
  NoFlyRouter nofly;                  // 禁飛區（節點讀 zones_file；空的 = 沒有）
  GridRouter grid;                    // 室內的牆（節點讀 occupancy_map，2026-12-13；空的 = 沒有）。有的話路上繞行改用它，禁飛區也畫進來
  // 起降點（UavFlight 記第一次起飛的位置時設；進場限速 cbf.home_approach_* 用，2026-12-09）
  bool have_home{false};
  Vec3 home;

  bool airborne{false};               // TakeOff 完成（解鎖狀態不見了就重來）
  bool battery_critical{false};       // 一旦觸發就不再恢復
  Vec3 waypoint;                      // 目前任務的航點
  double arrival{-1.0};               // 到達目前任務的時刻；< 0 還沒到
  std::vector<Vec3> reported_fires;   // 已回報的火點（map ENU）
  std::vector<TaskId> fire_tasks;   // 和 reported_fires 對應的地面處置任務

  // 這個位置的火已經有地面處置任務（自己報的，或 cbba_node 轉來的別台報的；離 fire_dedup_radius 以內）
  bool fireReported(const Vec3 & p) const;
  // 這個地面處置任務是自己建立的（不是別台報的）
  bool ownFireTask(TaskId task_id) const;
  // 符合火警條件（tag、confidence ≥ min_conf、張數 ≥ min_frames、max_age 秒內）、還沒回報過的火點；沒有就 nullopt
  std::optional<FireObservation> newFire(unsigned tag, double min_conf, int min_frames, double max_age) const;
  // 建立地面處置任務（地面的點，z = 0），記下火點和任務；回傳 task_id
  TaskId reportFire(const Vec3 & p);
  // 離 p fire_dedup_radius 以內的地面處置任務：先找自己建立的，再找別台的（task_announced）；沒有就 nullopt
  std::optional<TaskId> fireTaskNear(const Vec3 & p) const;

private:
  void logAvoidEvents(const std::vector<AvoidEvent> & events);

  std::set<std::pair<TaskId, std::uint64_t>> reported_;
  double encounter_min_{-1.0};       // 這次接近的最近距離；< 0 沒有在接近
  std::string nofly_log_;            // 最後印過的禁飛區狀態（變了才印）
  std::string nofly_push_log_;       // 避碰被禁飛區擋住的那一區（印過）
  MotionShaper motion_;              // CBF 的速度 → 平順的位置＋速度 setpoint
  CollisionAvoider avoider_;         // 避碰：每台鄰機的交會狀態（誰讓、往哪邊）
  ExecMode exec_mode_{ExecMode::IDLE};   // setExec 最後一次的狀態（路權的 busy）
};

}  // namespace uav_px4_bt
