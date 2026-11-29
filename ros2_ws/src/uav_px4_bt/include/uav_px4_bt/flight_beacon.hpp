// 飛行層的位置廣播（避碰用，2026-10-09）：每台無人機 10 Hz 送自己的位置與速度，收到的鄰機給 CBF 用。
//
// 和 CBBA 的協定版本 2 分開（不同的 UDP 埠、不同的 magic），CBBA 的封包格式、機器狗都不受影響：
//   - AGENT_STATE 每 0.5 s 一次、沒有速度，5 m/s 時位置差到 2.5 m，不夠避碰用
//   - 避碰只需要「直接聽得到」的鄰機（會撞到的一定很近），所以不轉送、不去重複、不確認
//
// 格式（大端序，版本 3：50 B；版本 2：46 B，沒有最後一欄；版本 1：42 B，再少巡邏預約）：
//   magic 0x4346（'CF'）2 | version 1 | sender_id 2 | session_id 8 | sequence 4 | flags 1 |
//   x、y、z 4×3 | vx、vy、vz 4×3（map ENU，float32）|
//   patrol_goal 2 | patrol_hold 2（版本 2，2026-11-27：巡邏點預約）|
//   intent_vx、intent_vy 2×2（版本 3，2026-11-29：打算的水平速度，int16、cm/s）
//   intent：避碰這一刻想飛的速度（VO 之後、加速度限制之前）。鄰機用它預測，不用當下的速度：從懸停加速中的那台
//   當下速度偏低，預測太樂觀、衝突抓得太晚（2026-11-29 yard demo，起飛後交叉最近 1.00 m；test_avoidance 的
//   DepartureCrossingFromAdjacentPads）。收到版本 1、2 時沒有 intent，照舊用 vx、vy
//   patrol_goal：正在前往或停留的例行巡邏點（patrolPointId(點名)，0 = 沒有）；patrol_hold：預約還剩幾秒（0.1 s 為單位）。
//   用剩下的時間、不用絕對時刻（各機不用對時）；收端用收到的時間 + 剩下的時間當到期。收端照樣接受版本 1（沒有預約）
//   flags bit 0 在空中（armed 且沒有 landed）、bit 1 位置有效、bit 2 執行任務中（前往或停留；待命的會讓路）、
//         bit 3 停住（2026-11-07 起：沒有移動意圖——已到目標，或 BT 沒在控制；避碰時移動中的讓它。
//         2026-10-24～11-06 是「任務中懸停」：執行中而且到了任務點；欄位名稱 task_hover 沿用）。
//         加 bit 不改大小、不改版本：舊的程式收到新封包會忽略 bit 3，新的收到舊封包讀成 0
// 收端只保留每台最新的一筆：同一個 session 的 sequence 比較舊就丟掉；換 session（重開機）直接接受。
// 資料的年齡用收到的時間算（不用對時）。
#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "uav_px4_bt/cbf.hpp"

namespace uav_px4_bt
{

constexpr std::uint16_t kBeaconMagic = 0x4346;
constexpr std::uint8_t kBeaconVersion = 3;
constexpr std::size_t kBeaconSize = 50;
constexpr std::size_t kBeaconSizeV2 = 46;
constexpr std::size_t kBeaconSizeV1 = 42;

// 例行巡邏點的編號（點名的 FNV-1a 16 位元；0 保留給「沒有」）：各台的路線檔用同樣的點名就對得上
inline std::uint16_t patrolPointId(const std::string & name)
{
  std::uint32_t h = 2166136261u;
  for (const unsigned char c : name) {
    h = (h ^ c) * 16777619u;
  }
  const auto id = static_cast<std::uint16_t>((h >> 16) ^ (h & 0xFFFF));
  return id == 0 ? 1 : id;
}

struct Beacon
{
  std::uint16_t sender{0};
  std::uint64_t session{0};
  std::uint32_t sequence{0};
  bool airborne{false};
  bool position_valid{false};
  bool busy{false};
  bool task_hover{false};
  Vec3 position;
  Vec3 velocity;
  std::uint16_t patrol_goal{0};   // 0 = 沒有預約
  double patrol_hold{0.0};        // 預約還剩幾秒
  Vec3 intent;                    // 打算的水平速度（z 不用）
  bool has_intent{false};         // 版本 3 才有
};

// 別台的巡邏點預約（還沒到期的）
struct PatrolReservation
{
  std::uint16_t agent{0};
  std::uint16_t point{0};
  double remain{0.0};
};

std::vector<std::uint8_t> encodeBeacon(const Beacon & b);
// 長度、magic、version 不對（版本 3 是 50 B、版本 2 是 46 B、版本 1 是 42 B），或 sender = 0 時回傳空
std::optional<Beacon> decodeBeacon(const std::uint8_t * data, std::size_t size);

// 每台鄰機最新的一筆
class NeighborTable
{
public:
  explicit NeighborTable(std::uint16_t self_id)
  : self_id_(self_id) {}

  // 收到的封包；自己的、舊的、格式不對的回傳 false
  bool receive(const std::uint8_t * data, std::size_t size, double now);
  // 在空中、位置有效、timeout 內有更新的鄰機（age = now − 收到的時間）
  std::vector<Neighbor> neighbors(double now, double timeout) const;
  // 還沒到期的巡邏點預約（到期 = 收到的時間 + patrol_hold；地面上的也算：剛降落的那台可能馬上起飛回去）
  std::vector<PatrolReservation> reservations(double now) const;

private:
  struct Entry
  {
    Beacon beacon;
    double received{0.0};
  };
  std::uint16_t self_id_;
  std::map<std::uint16_t, Entry> table_;
};

}  // namespace uav_px4_bt
