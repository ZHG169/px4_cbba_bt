#include "uav_px4_bt/bt_nodes.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

namespace uav_px4_bt
{

namespace
{
std::string taskName(TaskId id)
{
  return taskHex(id);
}

std::string fmt(const char * f, double a, double b, double c)
{
  char buf[160];
  std::snprintf(buf, sizeof(buf), f, a, b, c);
  return buf;
}
}  // namespace

// ===========================================================================
// UavContext
// ===========================================================================
double UavContext::moveTo(const Vec3 & goal, bool yield_to_busy)
{
  (void)yield_to_busy;   // 2026-10-24 起由路權決定（見 bt_nodes.hpp）
  const VehicleState v = platform.vehicle();
  // 禁飛區（2026-12-08）：目標在裡面 → 邊線外最近的點；路上穿過 → 先飛繞行的角落（aim）
  std::string clamped_by;
  Vec3 target = nofly.empty() ? goal : nofly.clamp(goal, &clamped_by);
  NoFlyRoute route;
  route.next = target;
  // 室內的牆（2026-12-13，8F）：格子地圖的繞行取代禁飛區的可視圖（節點已經把禁飛區畫進格子裡）
  if (!grid.empty()) {
    bool moved = false;
    target = grid.clamp(target, &moved);
    if (moved && clamped_by.empty()) {
      clamped_by = "牆";
    }
    const GridRoute gr = grid.route(v.position, target);
    route.next = gr.next;
    route.detour = gr.detour;
    route.blocked = gr.blocked;
    route.zone = "牆";
  } else if (!nofly.empty()) {
    route = nofly.route(v.position, target);
  }
  const Vec3 aim = route.next;
  {
    char b[200] = "";
    if (!clamped_by.empty()) {
      std::snprintf(b, sizeof(b), "禁飛區：目標 (%.1f, %.1f) 在 %s 裡，改停在邊線外 (%.1f, %.1f)", goal.x, goal.y,
        clamped_by.c_str(), target.x, target.y);
    } else if (route.detour) {
      std::snprintf(b, sizeof(b), "禁飛區：直線會穿過 %s，繞行（往 (%.1f, %.1f)）", route.zone.c_str(), aim.x, aim.y);
    } else if (route.blocked) {
      std::snprintf(b, sizeof(b), "警告：禁飛區 %s 繞不過去，照直線飛", route.zone.c_str());
    }
    // 同一件事只印一次（繞行的角落換了也算同一件：只看區域）
    const std::string key = !clamped_by.empty() ? "clamp " + clamped_by : route.detour ? "detour " + route.zone :
      route.blocked ? "blocked " + route.zone : "";
    if (key != nofly_log_) {
      if (!key.empty()) {
        platform.log(b);
      } else if (!nofly_log_.empty() && nofly_log_.rfind("detour", 0) == 0) {
        platform.log("禁飛區：繞過了，直飛目標");
      }
      nofly_log_ = key;
    }
  }
  // 路權（2026-11-07）：只看移動意圖——已經到目標（還在修正幾公分也算）＝停住，否則在動（不看瞬間速度、busy）。
  // 停住放進位置廣播 flags bit 3（Px4Platform 另外把 BT 沒在控制的時候也當停住）
  const double hover_radius = std::max(2.0 * config.reach_tolerance, 0.5);
  const bool stopped = std::hypot(target.x - v.position.x, target.y - v.position.y) < hover_radius;
  platform.setTaskHover(stopped);
  const double now = platform.timeNow();
  // 進場限速（2026-12-09）：在自己的起降點附近慢慢飛（起飛離開、回來降落都是），經過停著的鄰機旁才剎得住
  const CbfParams cbf = have_home ? approachLimited(config.cbf, v.position, home) : config.cbf;
  const AvoidOutput out = avoider_.step({v.position, aim, {stopped, platform.agentId()}, v.velocity,
      motion_.referenceVelocity(now, v.velocity), motion_.sinceLast(now, 0.05)}, platform.neighbors(), cbf);
  logAvoidEvents(out.events);
  platform.setIntentVelocity(out.intent);
  // 避碰的結果不能把自己推進禁飛區（2026-12-09）：1 s 內會進去 → 拿掉朝禁飛區那一面的分量
  std::string pushed;
  const Vec3 cmd = nofly.empty() ? out.velocity : nofly.limitVelocity(v.position, out.velocity, 1.0, 0.3, &pushed);
  if (!pushed.empty() && out.active_neighbors > 0 && nofly_push_log_ != pushed) {
    platform.log("禁飛區：避碰讓路時不往 " + pushed + " 裡面推，只沿著邊線");
  }
  nofly_push_log_ = out.active_neighbors > 0 ? pushed : "";
  const Setpoint sp = motion_.step(platform.timeNow(), v.position, v.velocity, cmd, aim,
      out.active_neighbors > 0);
  platform.setSetpoint(sp.position, sp.velocity);
  // 一次「接近」（最近鄰機 < 1.5 × safe_radius）結束時印這次的最近距離：懸停時鄰機在影響範圍內、
  // 互相推開到平衡點是正常的，不印
  const bool close = out.min_distance >= 0.0 && out.min_distance < 1.5 * config.cbf.safe_radius;
  if (close) {
    encounter_min_ = encounter_min_ < 0.0 ? out.min_distance : std::min(encounter_min_, out.min_distance);
  } else if (encounter_min_ >= 0.0) {
    platform.log(fmt("避碰：這次最接近鄰機 %.2f m（安全距離 %.1f m）", encounter_min_, config.cbf.safe_radius, 0));
    encounter_min_ = -1.0;
  }
  return norm(target - v.position);
}

bool UavContext::fireReported(const Vec3 & p) const
{
  return fireTaskNear(p).has_value();
}

bool UavContext::ownFireTask(TaskId task_id) const
{
  return std::find(fire_tasks.begin(), fire_tasks.end(), task_id) != fire_tasks.end();
}

std::optional<FireObservation> UavContext::newFire(unsigned tag, double min_conf, int min_frames,
  double max_age) const
{
  const double now = platform.timeNow();
  for (const FireObservation & o : platform.fireObservations()) {
    if (o.tag_id == tag && now - o.received <= max_age && o.frames >= min_frames && o.confidence >= min_conf &&
      !fireReported(o.position))
    {
      return o;
    }
  }
  return std::nullopt;
}

TaskId UavContext::reportFire(const Vec3 & p)
{
  // 地面處置任務：地面上的點（z = 0），無人機不出價、機器狗接
  const TaskId id = platform.createTask(kTaskGroundIntervention, {p.x, p.y, 0.0},
      config.fire_task_value, config.fire_task_duration, config.fire_task_deadline);
  reported_fires.push_back(p);
  fire_tasks.push_back(id);
  platform.log("廣播地面處置任務 " + taskName(id) + fmt("：(%.1f, %.1f)", p.x, p.y, 0));
  return id;
}

std::optional<TaskId> UavContext::fireTaskNear(const Vec3 & p) const
{
  for (std::size_t i = 0; i < reported_fires.size() && i < fire_tasks.size(); ++i) {
    if (std::hypot(reported_fires[i].x - p.x, reported_fires[i].y - p.y) <= config.fire_dedup_radius) {
      return fire_tasks[i];
    }
  }
  // 別台報過的（cbba_node 的 task_announced，2026-10-14）：BT 的 blackboard 只在這台，別台的要從 CBBA 來
  for (const KnownGroundTask & g : platform.groundTasks()) {
    if (std::hypot(g.position.x - p.x, g.position.y - p.y) <= config.fire_dedup_radius) {
      return g.task_id;
    }
  }
  return std::nullopt;
}

void UavContext::logAvoidEvents(const std::vector<AvoidEvent> & events)
{
  for (const AvoidEvent & e : events) {
    char buf[220] = {};
    const unsigned id = e.neighbor;
    switch (e.kind) {
      case AvoidEvent::Kind::START:
        std::snprintf(buf, sizeof(buf), "避碰：預測 %.1f s 後和 uav%u 最近 %.2f m（現在 %.2f m）→ %s", e.t_cpa, id, e.d_cpa,
          e.distance, e.self_yields ? "我讓行（VO 繞）" : "對方讓行，我直行");
        break;
      case AvoidEvent::Kind::RELEASE:
        if (e.distance < 0.0) {
          std::snprintf(buf, sizeof(buf), "避碰：和 uav%u 解除（沒有位置廣播了）", id);
        } else {
          std::snprintf(buf, sizeof(buf), "避碰：和 uav%u 解除（%s%s，現在 %.2f m）", id,
            e.self_yields ? "我讓行" : "對方讓行",
            e.side > 0 ? "、往左繞" : (e.side < 0 ? "、往右繞" : ""), e.distance);
        }
        break;
      case AvoidEvent::Kind::VO_SLOW:
        std::snprintf(buf, sizeof(buf), "避碰：保持速度繞不開，降到名目速度的 %.0f %%", 100.0 * e.speed_frac);
        break;
      case AvoidEvent::Kind::EMERGENCY_ON:
        std::snprintf(buf, sizeof(buf), "警告：避碰緊急退讓（最近鄰機 %.2f m，CBF 違反 %.2f m/s）", e.distance, e.worst);
        break;
      case AvoidEvent::Kind::EMERGENCY_OFF:
        std::snprintf(buf, sizeof(buf), "避碰：緊急退讓結束（最近鄰機 %.2f m）", e.distance);
        break;
    }
    platform.log(buf);
  }
}

void UavContext::setExec(ExecMode mode, double remaining, const AssignedTask * active)
{
  exec_mode_ = mode;
  ExecStatus s;
  s.mode = mode;
  s.preemptible = true;     // 無人機隨時可以改飛別的任務
  s.remaining = remaining;
  if (active != nullptr && active->task_id != 0) {
    s.active_task = active->task_id;
    s.active_version = active->version;
  }
  platform.setExecStatus(s);
}

}  // namespace uav_px4_bt
