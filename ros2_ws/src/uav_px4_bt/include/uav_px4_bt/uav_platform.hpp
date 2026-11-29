// BT 節點和外界之間的介面（2026-10-09）：ROS 節點（uav_bt_node）實作它，測試用假的實作。
// BT 節點本身不碰 ROS、PX4，只透過這裡讀狀態、下指令，所以整棵樹可以不開模擬器測（test_tree）。
#pragma once

#include <cstdint>
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

#include "uav_px4_bt/cbf.hpp"

namespace uav_px4_bt
{

// task_id（2026-11-11，協定版本 4）：64 位元。舊型 ID（上半 32 位元是 0）＝ 機號 × 65536 + 流水號，數值同以前；
// 版本 4 ID（建立者 16 ｜ 世代 16 ｜ 流水號 32）只由 cbba_node／閘道產生。BT 只接收、保存、比較、回傳，不拆欄位
using TaskId = std::uint64_t;

// log 用：舊型照以前印 8 位十六進位；版本 4 印 建立者.世代.流水號（和 cbba_core 的 taskName 相同）
inline std::string taskHex(TaskId id)
{
  char b[32];   // 每段最多 8 位，留足空間（不觸發 -Wformat-truncation）
  if ((id >> 32) == 0) {
    std::snprintf(b, sizeof(b), "%08X", static_cast<unsigned>(id));
  } else {
    std::snprintf(b, sizeof(b), "%04X.%04X.%08X", static_cast<unsigned>(id >> 48),
      static_cast<unsigned>((id >> 32) & 0xFFFFu), static_cast<unsigned>(id & 0xFFFFFFFFu));
  }
  return b;
}

// 自己的狀態（map ENU）
struct VehicleState
{
  bool valid{false};          // 有 PX4 的位置、而且還在更新
  bool ready{false};          // PX4 起飛前檢查通過、位置有效（可以解鎖）
  Vec3 position;
  Vec3 velocity;
  double battery{-1.0};       // 0～100 %；負值 = 不知道
  bool armed{false};
  bool offboard{false};
  bool landed{true};
  // offboard 掉了的原因（2026-10-17）：PX4 vehicle_status 的 failsafe、failsafe_and_user_took_over。
  // failsafe = 0 時 offboard 掉了 = 人切了模式（遙控器、地面站）；= 1 = PX4 自己的失效保護
  bool failsafe{false};
  bool user_took_over{false};
};

// cbba_node 的 current_task（task_id = 0 表示沒有任務）。version 2026-10-12 起固定 0（介面不帶指派版本）
struct AssignedTask
{
  TaskId task_id{0};
  std::uint8_t type{0};
  Vec3 position;
  double duration{0.0};
  std::uint64_t version{0};

  bool operator==(const AssignedTask & o) const {return task_id == o.task_id && version == o.version;}
  bool operator!=(const AssignedTask & o) const {return !(*this == o);}
};

// apriltag_fire_detector 的結果（每個 tag 最新的一筆）
struct FireObservation
{
  std::uint32_t tag_id{0};
  double confidence{0.0};
  int frames{0};
  Vec3 position;
  double received{0.0};       // 收到的時間（platform 的 now）
};

// 全隊已知的地面處置任務（cbba_node 的 task_announced，2026-10-14）：火點去重複要算進別台報過的
struct KnownGroundTask
{
  TaskId task_id{0};
  Vec3 position;              // 火點（map ENU，z = 0）
};

// swarm_interfaces/ExecState 的值
enum class ExecMode : std::uint8_t { IDLE = 0, NAVIGATING = 1, EXECUTING = 2, NON_INTERRUPTIBLE = 3, STOPPING = 4, FAULT = 5 };

struct ExecStatus
{
  ExecMode mode{ExecMode::IDLE};
  bool preemptible{true};
  double remaining{-1.0};
  TaskId active_task{0};    // 0 = 沒有
  std::uint64_t active_version{0};
};

constexpr std::uint8_t kTaskAirRecon = 1;
constexpr std::uint8_t kTaskGroundIntervention = 2;

class UavPlatform
{
public:
  virtual ~UavPlatform() = default;

  virtual double timeNow() const = 0;                   // 秒，單調
  virtual VehicleState vehicle() const = 0;
  virtual std::vector<Neighbor> neighbors() const = 0;  // 位置廣播收到的鄰機
  virtual std::vector<FireObservation> fireObservations() const = 0;

  // 速度命令（map ENU，沒有位置）：起飛前送零速度等用；每個 tick 由目前在跑的動作節點設定
  virtual void setVelocity(const Vec3 & velocity) = 0;
  // 位置＋速度前饋（map ENU）：一般的移動、懸停（UavContext::moveTo 經過運動平滑層之後）；
  // 這個 tick 沒有動作節點設定時，節點層保持上一次的位置（速度 0）
  virtual void setSetpoint(const Vec3 & position, const Vec3 & velocity) = 0;
  virtual void requestOffboardAndArm() = 0;             // 呼叫的人負責節流
  virtual void requestReturnToLaunch() = 0;
  virtual void stopOffboard() = 0;                      // 不再送 offboard setpoint（交給 PX4 的自動模式）
  // 原地降落（PX4 的 NAV_LAND，2026-11-26 uav_adapter 的 return_to_dock）：停止 offboard、交給 PX4 降落；落地後 PX4 自己上鎖
  virtual void requestLand() {stopOffboard();}
  // 只切 offboard 模式、不解鎖（2026-11-26）：降落後 PX4 停在 Land 模式，Land 模式不能解鎖、起飛前檢查不過；
  // 先開始送 setpoint、切到 offboard，起飛前檢查通過後再照常解鎖
  virtual void requestOffboardMode() {}

  virtual void reportResult(const AssignedTask & task, bool success, const std::string & detail) = 0;
  // 建立任務（ReportFireEvent）：回傳 task_id
  virtual TaskId createTask(std::uint8_t type, const Vec3 & position, double value,
    double duration, double deadline) = 0;
  virtual void setExecStatus(const ExecStatus & status) = 0;
  // 任務已經結束（cbba_node 的 task_closed：完成或取消）。2026-10-13：火警懸停監控等地面處置完成用
  virtual bool taskClosed(TaskId /*task_id*/) const {return false;}
  // 全隊已知的地面處置任務（含別台建立的）。2026-10-14：別台報過的火不再發布、不轉向
  virtual std::vector<KnownGroundTask> groundTasks() const {return {};}
  virtual void log(const std::string & text) = 0;
  // 自己的機號（位置廣播的 sender_id；避碰的路權同狀態時比機號）。測試用的平台預設 0（2026-10-24）
  virtual std::uint16_t agentId() const {return 0;}
  // 任務中懸停（BT 已經到任務點、正在停留／辨識／監控）：放進位置廣播的 flags bit 3，避碰時路權最高（2026-10-24）
  virtual void setTaskHover(bool /*hover*/) {}
  // 打算的水平速度（避碰的 VO 結果）：放進位置廣播，鄰機用它預測（2026-11-29）
  virtual void setIntentVelocity(const Vec3 & /*velocity*/) {}
};

}  // namespace uav_px4_bt
