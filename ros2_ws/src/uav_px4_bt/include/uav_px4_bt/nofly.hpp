// 禁飛區繞行（2026-12-08；使用者：禁狗區縮小、加無人機禁飛區）
//
// zones.geojson 裡 no_entry 含 uav 的區域。CBBA（fitness 的 ZONE_FORBIDDEN）、展開器（preflight 把觀察點移出去）、
// TaskSpec 檢查（NO_FLY_ZONE）只管「目的地」在不在禁飛區；這裡管「路上」：所有移動都經過 UavContext::moveTo，
// 它在送出 setpoint 之前問這裡下一個要飛去的點：
//   - 直線不穿過禁飛區 → 照原目標
//   - 穿過 → 禁飛區角落（外加 clearance）的可視圖＋Dijkstra 找最短路，回傳路上的第一個點；每個週期重算（已經看得到目標
//     就直接飛過去，不用到每個角落）
//   - 目標本身在禁飛區裡（例如 track 的人走進去）→ 改成禁飛區外最近的點（clamp），停在邊線外
//   - 自己已經在禁飛區裡（模擬開始的位置、被推進去）→ 那一區不擋，直接飛出去
// 區域用多邊形的外框矩形（yard 的區域都是軸對齊的矩形，同 docker/scripts/zone_path.py）。高度不看（禁飛區從地面到天空）。
// 不依賴 ROS：節點讀 zones_file 後用 setZones 給。
#pragma once

#include <string>
#include <vector>

#include "uav_px4_bt/cbf.hpp"

namespace uav_px4_bt
{

struct NoFlyBox
{
  std::string id;
  double x0{0.0}, x1{0.0}, y0{0.0}, y1{0.0};   // 外框（map ENU，x0 < x1、y0 < y1）
};

struct NoFlyRoute
{
  Vec3 next;                // 這個週期要飛去的點（z 照目標）
  bool detour{false};       // next 是繞行的角落（不是目標）
  std::string zone;         // 擋住直線的禁飛區（detour 時）
  bool blocked{false};      // 找不到繞得過去的路（照直線飛，節點印警告）
};

class NoFlyRouter
{
public:
  // clearance：角落離禁飛區多遠（m）；直線離禁飛區不到 clearance / 2 就算穿過
  void setZones(std::vector<NoFlyBox> zones, double clearance = 1.0);
  bool empty() const {return zones_.empty();}
  const std::vector<NoFlyBox> & zones() const {return zones_;}
  double clearance() const {return clearance_;}

  // 目標在禁飛區裡或離邊線不到 clearance → 移到禁飛區外最近的點（離邊線 clearance）；否則原樣。z 不變
  Vec3 clamp(const Vec3 & goal, std::string * zone = nullptr) const;
  // 從 from 飛往 goal（已經 clamp 過）：這個週期要飛去的點
  NoFlyRoute route(const Vec3 & from, const Vec3 & goal) const;
  // (x, y) 在哪個禁飛區裡（不外加）；沒有 → 空字串
  std::string zoneAt(double x, double y) const;
  // 避碰算完的速度（2026-12-09）：照這個速度 horizon 秒後會進禁飛區（外加 margin）→ 拿掉朝那一面的分量（沿著邊線的保留，
  // 照樣讓得開別台）。避碰（VO、CBF）不知道禁飛區，兩台在禁飛區角落交會時讓路的那台被推進去（itest 20261209_124543）。
  // 自己已經在禁飛區裡時不改（要能飛出去）。zone 回傳被擋的區域
  Vec3 limitVelocity(const Vec3 & pos, const Vec3 & vel, double horizon = 1.0, double margin = 0.3,
    std::string * zone = nullptr) const;

private:
  std::vector<NoFlyBox> zones_;
  double clearance_{1.0};
};

}  // namespace uav_px4_bt
