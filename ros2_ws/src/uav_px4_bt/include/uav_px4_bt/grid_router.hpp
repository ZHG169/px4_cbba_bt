// 室內的牆：格子地圖上的繞行（2026-12-13，8F 室內情境，docs/sim_8f_plan.md）
//
// yard 的禁飛區是幾個大矩形（NoFlyRouter：角落的可視圖）；8F 的牆是上千個小矩形，可視圖太慢。這裡改用格子地圖：
// 和狗的 Nav2 同一張（site-config/<場景>/map.pgm，Gazebo 的牆就是它擠出來的），佔用格往外加寬 clearance 當成不能飛，
//   - 直線看得到目標（加寬後的格子都沒擋）→ 照原目標
//   - 擋住 → A*（8 連通、八方向距離當估計）找路，回傳路上「從現在位置看得到的最遠點」（不用每一格都去）；
//     目標換了、或已經看不到路上的任何點（被推離路線）才重算
//   - 目標本身在牆裡或加寬範圍內 → 改成最近的可以飛的格子（clamp）
//   - 自己在加寬範圍內（剛起飛、被推進去）→ 先找最近的可以飛的格子當起點
// 牆的高度不看（牆 3.2 m 比飛行高度 2 m 高）。禁飛區的矩形（zones.geojson 的 no_entry uav）也可以畫進來（blockBox）。
// 不依賴 ROS：節點讀 pgm 後用 setMap 給
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "uav_px4_bt/cbf.hpp"

namespace uav_px4_bt
{

struct GridRoute
{
  Vec3 next;                // 這個週期要飛去的點（z 照目標）
  bool detour{false};       // next 是繞行路上的點（不是目標）
  bool blocked{false};      // 找不到路（照直線飛，節點印警告）
};

class GridRouter
{
public:
  // occupied：width × height，第 0 列是 y 最大的那一列（pgm 的順序）；true = 牆。origin 是左下角（map 座標）
  void setMap(int width, int height, double resolution, double origin_x, double origin_y,
    const std::vector<std::uint8_t> & occupied, double clearance);
  // 禁飛區的矩形也當成牆（加寬前呼叫；setMap 之後、加寬會重做）
  void blockBox(double x0, double y0, double x1, double y1);
  bool empty() const {return width_ == 0;}
  double clearance() const {return clearance_;}

  // 目標在牆裡或加寬範圍內 → 最近的可以飛的格子中心；否則原樣（z 不變）
  Vec3 clamp(const Vec3 & goal, bool * moved = nullptr) const;
  // 從 from 飛往 goal（clamp 過）：這個週期要飛去的點。會更新快取的路徑，所以不是 const
  GridRoute route(const Vec3 & from, const Vec3 & goal);
  // (x, y) 能不能飛（加寬後）；地圖外 = 能飛（室外、地圖沒畫到的地方不擋）
  bool free(double x, double y) const;
  // 兩點之間的直線都能飛
  bool lineFree(double x0, double y0, double x1, double y1) const;

private:
  struct Cell {int c{0}; int r{0};};
  bool inside(int c, int r) const {return c >= 0 && r >= 0 && c < width_ && r < height_;}
  bool freeCell(int c, int r) const {return !inside(c, r) || !blocked_[static_cast<std::size_t>(r) * width_ + c];}
  Cell cellOf(double x, double y) const;
  Vec3 center(const Cell & k, double z) const;
  bool nearestFree(const Cell & from, Cell & out) const;
  bool plan(const Cell & start, const Cell & goal);
  void inflate();

  int width_{0};
  int height_{0};
  double res_{0.05};
  double ox_{0.0};
  double oy_{0.0};
  double clearance_{0.5};
  std::vector<std::uint8_t> walls_;     // 原始（含 blockBox）
  std::vector<std::uint8_t> blocked_;   // 加寬後
  // 快取的路徑（目標格子一樣就沿用）
  std::vector<Cell> path_;
  bool has_goal_{false};
  Cell goal_cell_;
};

}  // namespace uav_px4_bt
