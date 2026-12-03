// 無人機執行 TaskSpec 一步（uav_adapter 的核心，2026-11-26；2-1b M1 第二步，registry/api.md 第 5 節的 ExecuteStep）
//
// uav_adapter 節點接管 PX4（起飛、降落、避碰、待命、低電量返航都在這裡），BT 只負責「這一步做什麼」，用
// /<ns>/execute_step（swarm_interfaces/ExecuteStep）呼叫；和狗的 BT 呼叫 Nav2、雲台一樣。這個類別不依賴 ROS：
// 節點把 Action 的 goal 解析成 StepGoal 給 start()，每個 tick 呼叫 tick()，結果用 takeOutcome() 拿。
//
// 動作（第一步 11/26：go_to、inspect、wait、return_to_dock；第三步 11/27：patrol、track）
//   go_to           飛到 location 的正上方（高度 params.altitude_m，沒給用巡檢高度）；到 reach_tolerance 內成功。
//                   standoff_m 是地面載具的（站在目標前），無人機在目標上方，收下不用
//   inspect         有 location 而且還沒到：先飛過去；到了懸停 duration_s（預設 5 s），期間看到的火（tag）記進 findings
//   wait            原地懸停 duration_s（在地上就在地上等）
//   return_to_dock  飛回起降點（第一次起飛的位置）上空 → PX4 原地降落 → 落地成功，之後停在地上（下一個要飛的步驟自動起飛）
//   patrol          依序飛過 waypoints（節點把 params.waypoints 或 area〔zones.geojson 的區域頂點〕換成座標），走 loops 圈
//                   （預設 1）；每點到 reach_tolerance 內就下一點，不停留
//   track           跟著目標：目標位置來自 target_agent（object "agent:<機號>"：鄰機在 CBBA 的位置，agent_presence；SITL 跟一隻狗）
//                   或**機上相機的偵測**（2026-12-02，M3：addSighting；label 是 object 的類別，例如 person:trk_88 → person）：
//                   先挑離 location（事件位置）最近、track_assoc_radius 內的，之後跟著同一個機上 track_id（換了就挑最近的）。
//                   看到過之後 track_lost_s（5）沒再看到 → E_TARGET_LOST；**一直沒看到**時照舊跟 location（目標最後出現的位置，
//                   位置更新由閘道改版、BT 重送這一步；M1 的行為）。停在目標旁 distance_m（預設 2）、巡檢高度；
//                   第一次到位算鎖定，鎖定後 duration_s（預設 30）成功
// 平台狀態機：LANDED（地上，含降落中）、AIRBORNE、EMERGENCY（低電量返航、被接管、PX4 失效保護）
//   要飛的步驟在 LANDED 時自動起飛（平台內部步驟 takeoff，不出現在 steps）；EMERGENCY 時拒絕或中止：
//   低電量返航 E_LOW_BATTERY；被接管、失效保護 E_SAFETY_STOP
// 逾時：goal 的 timeout_s；0 = 依距離估（距離 / 速度 × 2 ＋ duration ＋ timeout_margin）→ TIMEOUT（E_TIMEOUT）
// 新型任務飛行途中看到火：**只回報偵測**（takeSightings → 節點發 Detection 給閘道），不轉向、不自己建任務（2026-11-15 定案）；
// 待命時也看（UavFlight 的待命看火關掉，不建舊型任務）。看得到就每 detection_period 送一次（2026-11-26：event_manager 要
// 「分數 ≥ θ_on 持續 min_duration_s」的串流才成立事件，火是 5 s；只送一次會消退），log 只印第一次。
// 節點發的 Detection 的 track_id 是 0（靠位置關聯；tag 編號不是追蹤編號，2026-11-27）
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "uav_px4_bt/bt_nodes.hpp"
#include "uav_px4_bt/skeleton/uav_flight.hpp"

namespace uav_px4_bt
{

struct StepGoal
{
  std::uint64_t task_id{0};
  std::uint32_t step_id{0};
  std::string action;
  std::string object;
  bool has_location{false};
  Vec3 location;                              // map ENU（z 不用：高度照 altitude_m 或巡檢高度）
  std::map<std::string, std::string> params;  // 純量參數（JSON 的值轉成字串）
  double timeout_s{0.0};                      // 0 = 依距離估
  std::vector<Vec3> waypoints;                // patrol：航點（map ENU，z 不用）
  std::optional<std::uint16_t> target_agent;  // track：object "agent:<機號>"
};

enum class PlatformState : std::uint8_t { LANDED, AIRBORNE, EMERGENCY };
const char * platformStateName(PlatformState s);

enum class StepStatus : std::uint8_t { SUCCEEDED = 0, FAILED = 1, CANCELED = 2, TIMEOUT = 3 };

struct StepOutcome
{
  StepStatus status{StepStatus::SUCCEEDED};
  std::string failure_code;    // E_*；成功、取消時空字串
  std::string detail;
  std::string findings_json{"[]"};
};

struct StepFeedback
{
  std::string phase;           // takeoff、moving、capturing、waiting、landing、idle
  double progress{0.0};
};

// 看到的火（新的，dedup_radius 內只報一次）：節點轉成 Detection
struct FireSighting
{
  Vec3 position;
  std::uint32_t tag{0};
  double confidence{0.0};
  double t{0.0};
};

struct StepConfig
{
  double inspect_duration{5.0};    // inspect 沒給 duration_s
  double wait_duration{5.0};       // wait 沒給 duration_s
  double timeout_margin{30.0};
  unsigned fire_tag{101};          // 0 = 不看火
  double fire_min_confidence{0.85};
  int fire_min_frames{5};
  double fire_max_age{0.5};
  double fire_dedup_radius{3.0};
  double detection_period{0.5};
  double track_distance{2.0};      // track 沒給 distance_m
  double track_duration{30.0};     // track 沒給 duration_s
  double track_lost_s{5.0};        // 目標位置這麼久沒有更新 → E_TARGET_LOST
  double track_lock_radius{1.5};   // 離跟隨點這麼近算鎖定
  double track_assoc_radius{8.0};  // 機上偵測離目前的目標多近才算同一個（還沒跟上時以 location 為準）
  double track_sighting_age{1.0};  // 機上偵測多舊就不用
  // 接手（2026-12-02，M3 第 4 項；交接鏈「固定攝影機 → UAV」）：還沒跟上時，機上目標要離參考位置（goal 的 location＝
  // 監視器看到的最新位置，event_manager 改版時跟著更新）track_handover_radius 內、而且同一個機上編號連續 track_confirm_s
  // 都是唯一的候選，才算接手、開始跟。半徑內兩個候選離參考位置的差 < track_ambiguity_m → 分不出來，先不跟、在參考位置上空等
  double track_handover_radius{4.0};
  double track_confirm_s{1.0};
  double track_ambiguity_m{1.5};
  // 改版時 BT 先取消舊的 goal、再送新的：同一個任務、同一步的 track 在取消後這麼久內又來，追蹤狀態沿用
  double track_resume_s{3.0};    // 同一個火（dedup_radius 內）看得到時多久再送一次 Detection
};

class UavStepExecutor
{
public:
  UavStepExecutor(UavContext & ctx, UavFlight & flight, StepConfig config = StepConfig{});
  // track 的目標位置（鄰機的機號 → 位置；沒有、太舊 → nullopt）。節點用 agent_presence 實作
  void setTargetProvider(std::function<std::optional<Vec3>(std::uint16_t)> provider) {target_provider_ = std::move(provider);}

  // 開始一步。不合法、EMERGENCY 時回傳拒絕的結果（FAILED＋失敗碼），不開始。手上有步驟時先取消它（結果 CANCELED、
  // detail「被新的 goal 取代」，用 takeOutcome 拿）。
  // 例外（2026-12-02）：同一個任務、同一步的 track（閘道改版：監視器看到目標移動，BT 重送這一步）——手上正在做，
  // 或剛被取消 track_resume_s 內（BT 的哨兵先 halt、取消舊的 goal 才送新的）→ 追蹤狀態（看到的機上目標、鎖定、逾時）沿用，
  // 只換參考位置；新的參考位置離正在跟的目標超過 track_assoc_radius → 跟錯了，重新接手
  std::optional<StepOutcome> start(const StepGoal & goal);
  void cancel(const std::string & why);
  bool active() const {return active_;}
  // 每個 tick，flight.update() 之後呼叫：有步驟時執行它，沒有時待命（在空中照 UavFlight 待命；地上停著）
  void tick(FlightEvent event);
  std::optional<StepOutcome> takeOutcome();
  StepFeedback feedback() const {return feedback_;}
  PlatformState platformState() const;
  // EMERGENCY 的原因：failure_code（低電量返航 E_LOW_BATTERY；被接管、失效保護 E_SAFETY_STOP）與說明；
  // 不是 EMERGENCY 時兩個都是空字串。/<ns>/platform_state 和拒絕新步驟共用
  std::string emergencyCode() const;
  std::string emergencyDetail() const;
  std::vector<FireSighting> takeSightings();
  // 機上相機的偵測（2026-12-02，M3）：track 用來跟會動的目標。label 是類別（person…），track_id 是機上偵測器自己的編號
  void addSighting(const std::string & label, std::uint32_t track_id, const Vec3 & position, double now);
  // track 正在跟的目標（機上相機看到過才有；給 BT 回報定位用，經 ExecuteStep 的 feedback）
  struct TrackedTarget
  {
    Vec3 position;
    std::uint32_t track_id{0};   // 機上偵測器的編號
    bool locked{false};          // 已經跟上（到跟隨位置）
  };
  std::optional<TrackedTarget> trackedTarget() const;

private:
  bool needsFlight() const;
  // 起飛後（或在空中開始時）的第一個階段
  void enterWork(double now);
  std::optional<Vec3> trackTarget(double now);
  double altitude() const;
  double param(const char * name, double fallback) const;
  void finish(StepStatus status, const std::string & code, const std::string & detail);
  void watchFire(double now);
  // 飛到 target（水平）；回傳 true = 到了
  bool flyTo(const Vec3 & target, double now);

  UavContext & ctx_;
  UavFlight & flight_;
  StepConfig config_;

  bool active_{false};
  StepGoal goal_;
  double started_{0.0};
  double deadline_{0.0};
  enum class Stage { TAKEOFF, MOVE, HOLD, LAND, PATROL, TRACK } stage_{Stage::MOVE};
  std::size_t patrol_i_{0};
  int patrol_loop_{0};
  int patrol_loops_{1};
  double lock_start_{-1.0};        // track：第一次到位的時刻；< 0 還沒鎖定
  double target_seen_{0.0};        // track：最後一次拿到目標位置
  Vec3 last_target_;
  struct OnboardSighting { std::string label; std::uint32_t track_id{0}; Vec3 position; double t{0.0}; };
  std::vector<OnboardSighting> onboard_;    // 最近的機上偵測（每個 label＋track_id 只留最新的）
  bool sighted_{false};             // track：這一步看到過目標（已接手）
  std::uint32_t pending_track_{0};  // track：接手確認中的機上編號（0 = 沒有）
  double pending_since_{0.0};
  bool ambiguous_logged_{false};
  std::uint64_t track_cancel_task_{0};  // 最近被取消的 track（沿用追蹤狀態用；0 = 沒有）
  std::uint32_t track_cancel_step_{0};
  double track_cancel_t_{0.0};
  std::uint32_t sight_track_{0};    // track：正在跟的機上 track_id（0 = 還沒選）
  std::string extra_findings_;     // 動作自己的 findings（track），和看到的火一起放進結果
  std::function<std::optional<Vec3>(std::uint16_t)> target_provider_;
  double move_from_{0.0};          // 開始移動時離目標多遠（進度用）
  double hold_start_{0.0};
  Vec3 hold_at_;
  std::vector<FireSighting> seen_in_step_;   // inspect 的 findings
  std::optional<StepOutcome> outcome_;
  StepFeedback feedback_{"idle", 0.0};
  struct Reported { Vec3 position; double last{0.0}; };
  std::vector<Reported> reported_fires_;
  std::vector<FireSighting> sightings_;
};

}  // namespace uav_px4_bt
