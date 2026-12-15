#include "swarm_events/expander.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <sstream>

#include "cbba_core/task_meta.hpp"
#include "swarm_cbba/spec_validator.hpp"
#include "swarm_cbba/task_spec_validator.hpp"

namespace swarm_events
{

namespace
{

constexpr double kAnchorStep = 0.5;
constexpr double kAnchorReach = 30.0;

std::string fmt2(double v)
{
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.2f", v);
  return buf;
}

double polygonArea(const swarm_cbba::Zone & z)
{
  double a = 0.0;
  for (std::size_t i = 0; i + 1 < z.polygon.size(); ++i) {
    a += z.polygon[i][0] * z.polygon[i + 1][1] - z.polygon[i + 1][0] * z.polygon[i][1];
  }
  return std::fabs(a) / 2.0;
}

// ---------- {incident.*} 代換與 YAML → JSON ----------
struct Subst
{
  std::map<std::string, std::string> values;

  std::string apply(std::string text) const
  {
    for (const auto & [key, value] : values) {
      for (std::size_t pos = text.find(key); pos != std::string::npos; pos = text.find(key, pos + value.size())) {
        text.replace(pos, key.size(), value);
      }
    }
    if (!text.empty() && text.back() == ':') {
      text.pop_back();   // "person:{incident.track_id}" 沒有 track_id → "person"
    }
    return text;
  }
};

// 純量的型別：YAML 有引號的一律是字串；否則 true／false 是布林、整個是數字的是數字，其他是字串
std::string scalarJson(const YAML::Node & node, const Subst & subst)
{
  const std::string text = node.Scalar();
  if (node.Tag() != "!") {
    if (text == "true" || text == "false") {
      return text;
    }
    if (!text.empty()) {
      char * end = nullptr;
      const double v = std::strtod(text.c_str(), &end);
      if (end != nullptr && *end == '\0' && std::isfinite(v)) {
        if (text.find_first_of(".eE") == std::string::npos) {
          return std::to_string(std::llround(v));
        }
        std::ostringstream os;
        os.precision(12);
        os << v;
        return os.str();
      }
    }
  }
  return cbba_core::jsonString(subst.apply(text));
}

std::string toJson(const YAML::Node & node, const Subst & subst)
{
  if (node.IsMap()) {
    std::string out = "{";
    bool first = true;
    for (const auto & kv : node) {
      out += (first ? "" : ",") + cbba_core::jsonString(kv.first.as<std::string>()) + ":" + toJson(kv.second, subst);
      first = false;
    }
    return out + "}";
  }
  if (node.IsSequence()) {
    std::string out = "[";
    for (std::size_t i = 0; i < node.size(); ++i) {
      out += (i ? "," : "") + toJson(node[i], subst);
    }
    return out + "]";
  }
  if (node.IsScalar()) {
    return scalarJson(node, subst);
  }
  return "null";
}

// 看的目標（inspect.location）：設備的位置，其他是事件位置（觀察點可能是 poi、設備觀察姿態、禁區外的安全點、偏移）
struct LookAt
{
  double x{0.0}, y{0.0}, z{0.0};
};

// 第一個沒寫 location 的 go_to 的 params.standoff_m（沒有 → 0）
double firstGoToStandoff(const RoleRule & r)
{
  for (std::size_t i = 0; i < r.steps.size(); ++i) {
    const YAML::Node s = r.steps[i];
    if (s["action"] && s["action"].as<std::string>() == "go_to" && !s["location"]) {
      const YAML::Node p = s["params"];
      return p && p["standoff_m"] ? p["standoff_m"].as<double>() : 0.0;
    }
  }
  return 0.0;
}

// 一個角色的 steps → JSON 陣列。wait_for 的角色名稱換成 role_index；fill = true 時沒寫 location 的 go_to 填觀察點、
// 沒寫 location 的 inspect 填看的目標（2026-11-25：展開器給 go_to.location、standoff_m 與 inspect.location）。
// stand（2026-11-28）：展開器算好的站位：第一個沒寫 location 的 go_to 填它、params 拿掉 standoff_m（BT 照著站、不再自己退）
std::string stepsJson(const RoleRule & r, const Rule & rule, const Subst & subst, bool fill, double x, double y,
  double z, const LookAt & look, std::vector<std::string> * actions, std::set<int> * waits,
  const std::optional<std::array<double, 2>> & stand = std::nullopt)
{
  std::string out = "[";
  bool stand_used = false;
  for (std::size_t i = 0; i < r.steps.size(); ++i) {
    const YAML::Node step = r.steps[i];
    std::string s = "{";
    bool first = true;
    bool has_location = false;
    std::string action;
    const bool at_stand = stand && !stand_used && step["action"] && step["action"].as<std::string>() == "go_to" &&
      !step["location"];
    for (const auto & kv : step) {
      const std::string key = kv.first.as<std::string>();
      std::string value;
      if (at_stand && key == "params" && kv.second.IsMap()) {   // standoff_m 已經算進站位
        value = "{";
        bool pf = true;
        for (const auto & pk : kv.second) {
          if (pk.first.as<std::string>() == "standoff_m") {
            continue;
          }
          value += (pf ? "" : ",") + cbba_core::jsonString(pk.first.as<std::string>()) + ":" + toJson(pk.second, subst);
          pf = false;
        }
        value += "}";
      } else if (key == "wait_for") {
        value = "[";
        for (std::size_t k = 0; k < kv.second.size(); ++k) {
          const YAML::Node w = kv.second[k];
          const int idx = rule.roleIndex(w["role"] ? w["role"].as<std::string>() : "");
          if (waits != nullptr && idx >= 0) {
            waits->insert(idx);
          }
          value += (k ? "," : "") + std::string("{\"role_index\":") + std::to_string(std::max(idx, 0)) +
            ",\"milestone\":" + cbba_core::jsonString(w["milestone"] ? w["milestone"].as<std::string>() : "") + "}";
        }
        value += "]";
      } else {
        value = toJson(kv.second, subst);
      }
      if (key == "action") {
        action = kv.second.as<std::string>();
      }
      if (key == "location") {
        has_location = true;
      }
      s += (first ? "" : ",") + cbba_core::jsonString(key) + ":" + value;
      first = false;
    }
    if (at_stand) {
      s += ",\"location\":{\"x\":" + fmt2((*stand)[0]) + ",\"y\":" + fmt2((*stand)[1]) + ",\"z\":0.00}";
      stand_used = true;
    } else if (fill && action == "go_to" && !has_location) {
      s += ",\"location\":{\"x\":" + fmt2(x) + ",\"y\":" + fmt2(y) + ",\"z\":" + fmt2(z) + "}";
    }
    // track 也填（2026-11-28）：目標最後出現的位置（uav_adapter 的 track 沒有目標位置來源就拒絕）
    if (fill && (action == "inspect" || action == "track") && !has_location) {
      s += ",\"location\":{\"x\":" + fmt2(look.x) + ",\"y\":" + fmt2(look.y) + ",\"z\":" + fmt2(look.z) + "}";
    }
    s += "}";
    if (actions != nullptr && !action.empty()) {
      actions->push_back(action);
    }
    out += (i ? "," : "") + s;
  }
  return out + "]";
}

std::string roleSpec(const Rule & rule, const RoleRule & r, const std::string & steps)
{
  std::string spec = "{\"template\":" + cbba_core::jsonString(rule.name) + ",\"role\":" + cbba_core::jsonString(r.role) +
    ",\"steps\":" + steps;
  if (rule.report_policy && !rule.report_policy.IsNull()) {
    spec += ",\"report_policy\":" + toJson(rule.report_policy, Subst{});
  }
  return spec + "}";
}

Plan failed(Plan plan, const std::string & code, const std::string & reason)
{
  plan.ok = false;
  plan.code = code;
  plan.reason = reason;
  return plan;
}

std::string planJson(const Plan & plan, const Incident & inc)
{
  std::string j = "{\"schema_version\":\"1.0\",\"event_id\":" + cbba_core::jsonString(plan.event_id) +
    ",\"event_type\":" + cbba_core::jsonString(plan.event_type) + ",\"rule\":" + cbba_core::jsonString(plan.rule) +
    ",\"incident\":{\"revision\":" + std::to_string(plan.incident_revision) + ",\"location\":{\"frame\":\"map\",\"x\":" +
    fmt2(inc.x) + ",\"y\":" + fmt2(inc.y) + ",\"z\":" + fmt2(inc.z) + ",\"radius_m\":" + fmt2(inc.radius_m) +
    ",\"zone\":" + cbba_core::jsonString(plan.zone) + "},\"track_id\":" + cbba_core::jsonString(inc.track_id) + "}";
  if (!plan.roles.empty()) {
    const auto & r0 = plan.roles.front();
    j += ",\"priority\":\"P" + std::to_string(r0.priority) + "\",\"expires_s\":" + fmt2(r0.expires_s) +
      ",\"requires_approval\":" + (r0.requires_approval ? "true" : "false") +
      ",\"fallback_template\":" + cbba_core::jsonString(r0.fallback_template);
  }
  j += ",\"roles\":[";
  for (std::size_t i = 0; i < plan.roles.size(); ++i) {
    const auto & r = plan.roles[i];
    std::string caps = "[";
    for (std::size_t k = 0; k < r.required_capabilities.size(); ++k) {
      caps += (k ? "," : "") + cbba_core::jsonString(r.required_capabilities[k]);
    }
    caps += "]";
    j += (i ? "," : "") + std::string("{\"role\":") + cbba_core::jsonString(r.role) + ",\"platform\":" +
      cbba_core::jsonString(r.platform) + ",\"required_capabilities\":" + caps + ",\"optional\":" +
      (r.optional ? "true" : "false") + ",\"position\":{\"x\":" + fmt2(r.x) + ",\"y\":" + fmt2(r.y) + ",\"z\":" +
      fmt2(r.z) + "},\"location_source\":" + cbba_core::jsonString(r.location_source) + ",\"precedence\":" +
      std::to_string(r.precedence) + ",\"spec\":" + r.spec + "}";
  }
  j += "]";
  if (!plan.roles.empty()) {
    const auto & r0 = plan.roles.front();
    j += ",\"coupling\":{\"all_or_nothing\":" + std::string(r0.all_or_nothing ? "true" : "false") +
      ",\"distinct_agent_set\":" + std::to_string(r0.distinct_agent_set) + ",\"sync_window_s\":" +
      std::to_string(r0.sync_window_s) + "}";
  }
  return j + "}";
}

}  // namespace

std::string zoneAt(const swarm_cbba::Site & site, double x, double y)
{
  const swarm_cbba::Zone * best = nullptr;
  double best_area = 0.0;
  for (const auto & z : site.zones) {
    // 只是禁入範圍的（keep_out，2026-12-08）不是事件的所在區域：(−10, 0) 照舊是 Z_HV_B，不是裡面的禁狗區
    if (!z.keep_out && z.contains(x, y)) {
      const double a = polygonArea(z);
      if (best == nullptr || a < best_area) {
        best = &z;
        best_area = a;
      }
    }
  }
  return best ? best->id : std::string();
}

std::string forbiddenZone(const swarm_cbba::Site & site, const std::string & platform, double x, double y)
{
  if (platform == "any" || platform.empty()) {
    return "";
  }
  for (const auto & z : site.zones) {
    if (std::find(z.no_entry.begin(), z.no_entry.end(), platform) != z.no_entry.end() && z.contains(x, y)) {
      return z.id;
    }
  }
  return "";
}

namespace
{
// (x, y) 可以進、而且周圍 clearance 內（8 個方向）都不在這個平台的禁入區：錨點、站位共用（2026-11-30）
bool clearOfZones(const swarm_cbba::Site & site, const std::string & platform, double x, double y, double clearance)
{
  constexpr double kPi = 3.14159265358979323846;
  if (!forbiddenZone(site, platform, x, y).empty()) {
    return false;
  }
  // 室內的牆（2026-12-14，8F）：離牆也要 clearance（站位、錨點不能在牆上或貼著牆）
  if (site.walls.wallNear(x, y, clearance)) {
    return false;
  }
  for (int k = 0; k < 8; ++k) {
    const double a = kPi * k / 4.0;
    if (!forbiddenZone(site, platform, x + clearance * std::cos(a), y + clearance * std::sin(a)).empty()) {
      return false;
    }
  }
  return true;
}
}  // namespace

std::optional<std::array<double, 2>> safeAnchor(const swarm_cbba::Site & site, const std::string & platform,
  double x, double y, double clearance)
{
  if (forbiddenZone(site, platform, x, y).empty() && !site.walls.wallNear(x, y, clearance)) {
    return std::array<double, 2>{{x, y}};
  }
  // 由內往外繞圈找最近的「離邊線 ≥ clearance」的點（不停在邊線上：射線法在邊上的結果不一定，閘道可能判在區內，
  // itest G6 2026-11-23；也離開 Nav2 禁區層的膨脹，2026-11-30）。原本沿射線往外推固定距離，斜向時離邊線不到、
  // 而且會挑到比最近的點遠的地方
  constexpr double kPi = 3.14159265358979323846;
  for (double r = kAnchorStep; r <= kAnchorReach + 1e-9; r += kAnchorStep) {
    const int n = std::max(8, static_cast<int>(2.0 * kPi * r / kAnchorStep));
    for (int k = 0; k < n; ++k) {
      const double a = 2.0 * kPi * k / n;
      const double ox = x + r * std::cos(a);
      const double oy = y + r * std::sin(a);
      if (clearOfZones(site, platform, ox, oy, clearance)) {
        return std::array<double, 2>{{std::round(ox * 100.0) / 100.0, std::round(oy * 100.0) / 100.0}};
      }
    }
  }
  return std::nullopt;
}

const Station * crowdedBy(const std::vector<Station> & stations, const std::string & platform, double x, double y,
  double separation)
{
  const auto any = [](const std::string & p) {return p.empty() || p == "any";};
  for (const auto & s : stations) {
    if ((any(platform) || any(s.platform) || s.platform == platform) && std::hypot(s.x - x, s.y - y) < separation) {
      return &s;
    }
  }
  return nullptr;
}

std::optional<std::array<double, 2>> standPoint(const swarm_cbba::Site & site, const std::string & platform,
  double tx, double ty, double standoff, double clearance, const std::function<bool(double, double)> & extra)
{
  constexpr double kPi = 3.14159265358979323846;
  auto clear = [&](double x, double y) {   // 離邊線 ≥ clearance（＋呼叫者的條件：離別的站位夠遠）
      // 室內（2026-12-14）：站位要看得到目標——中間不能隔著牆（不然會挑到牆另一邊房間的空地，狗也走不到）
      return clearOfZones(site, platform, x, y, clearance) && !site.walls.wallBetween(tx, ty, x, y) &&
             (!extra || extra(x, y));
    };
  // 偏好的方向：背離最近的禁入區（區域頂點的平均當中心）；附近沒有禁入區 → 南邊（任意，固定才可重現）
  double pref = -kPi / 2.0;
  double best = 1e18;
  for (const auto & z : site.zones) {
    if (platform.empty() || platform == "any" ||
      std::find(z.no_entry.begin(), z.no_entry.end(), platform) == z.no_entry.end() || z.polygon.empty())
    {
      continue;
    }
    double cx = 0.0, cy = 0.0;
    const std::size_t n = z.polygon.size() > 1 ? z.polygon.size() - 1 : 1;
    for (std::size_t k = 0; k < n; ++k) {
      cx += z.polygon[k][0];
      cy += z.polygon[k][1];
    }
    cx /= n;
    cy /= n;
    const double d = std::hypot(tx - cx, ty - cy);
    if (d < best && d > 1e-6) {
      best = d;
      pref = std::atan2(ty - cy, tx - cx);
    }
  }
  for (double r = std::max(standoff, kAnchorStep); r <= standoff + 15.0 + 1e-9; r += kAnchorStep) {
    for (int k = 0; k <= 12; ++k) {   // 0、±15°、±30° … ±180°
      for (const int sign : {1, -1}) {
        if (k == 0 && sign < 0) {
          continue;
        }
        const double a = pref + sign * k * kPi / 12.0;
        const double x = tx + r * std::cos(a);
        const double y = ty + r * std::sin(a);
        if (clear(x, y)) {
          return std::array<double, 2>{{std::round(x * 100.0) / 100.0, std::round(y * 100.0) / 100.0}};
        }
      }
    }
  }
  return std::nullopt;
}

Plan expand(const Incident & incident, const EventRules & rules, const swarm_cbba::Registry & registry,
  const swarm_cbba::Site & site, const ExpandOptions & options)
{
  Plan plan;
  plan.event_id = incident.event_id;
  plan.event_type = incident.event_type;
  plan.incident_revision = incident.revision;
  const swarm_cbba::EventType * et = registry.eventType(incident.event_type);
  if (et == nullptr) {
    return failed(plan, "UNKNOWN_EVENT_TYPE", "事件類型 " + incident.event_type + " 不在 event_types.yaml");
  }
  plan.rule = options.rule.empty() ? et->default_rule : options.rule;
  const Rule * rule = rules.rule(plan.rule);
  if (rule == nullptr) {
    return failed(plan, "UNKNOWN_RULE", "沒有規則 " + (plan.rule.empty() ? std::string("（事件類型沒有 default_rule）") :
      plan.rule));
  }
  plan.zone = incident.zone.empty() ? zoneAt(site, incident.x, incident.y) : incident.zone;

  Subst subst;
  subst.values = {{"{incident.track_id}", incident.track_id}, {"{incident.object}", et->object_class},
    {"{incident.asset}", incident.asset}, {"{incident.zone}", plan.zone}, {"{incident.event_id}", incident.event_id}};

  const int priority = rule->priority ? *rule->priority : et->priority;
  const bool approval = rule->requires_approval ? *rule->requires_approval : et->requires_approval;
  std::uint8_t distinct = 0;
  for (const auto & d : rule->distinct) {
    const int idx = rule->roleIndex(d);
    if (idx >= 0) {
      distinct |= static_cast<std::uint8_t>(1u << idx);
    }
  }
  const auto count = static_cast<std::uint8_t>(rule->roles.size());

  for (std::size_t i = 0; i < rule->roles.size(); ++i) {
    const RoleRule & r = rule->roles[i];
    PlannedRole p;
    p.role = r.role;
    p.role_index = static_cast<std::uint8_t>(i);
    p.role_count = count;
    p.platform = r.platform;
    if (r.platform != "any") {
      const auto * pe = registry.platform(r.platform);
      p.platform_code = pe ? pe->code : 0;
    }
    p.required_capabilities = r.required_capabilities;
    p.priority = static_cast<std::uint8_t>(priority);
    p.optional = r.optional;
    p.skip_satisfies = r.skip_satisfies;
    p.all_or_nothing = rule->all_or_nothing;
    p.distinct_agent_set = distinct;
    p.sync_window_s = rule->sync_window_s;
    p.fallback_template = rule->fallback_template;
    p.requires_approval = approval;
    p.expires_s = et->expires_s;
    p.value = r.value;
    p.service_time_s = r.service_time_s;
    p.commit_radius_m = r.commit_radius_m;
    p.preempt_margin_pct = r.preempt_margin_pct;
    p.retarget = r.retarget;

    // ---- 1 位置 ----
    double x = incident.x + r.offset[0];
    double y = incident.y + r.offset[1];
    double z = incident.z;
    LookAt look{incident.x, incident.y, incident.z};
    p.location_source = "incident";
    const std::string kind = r.location.kind;
    const std::string value = subst.apply(r.location.value);
    if (kind == "poi") {
      const swarm_cbba::Poi * best = nullptr;
      double best_d = 0.0;
      for (const auto & poi : site.pois) {
        if (poi.role != value || poi.zone != plan.zone || (r.platform != "any" && poi.platform != r.platform)) {
          continue;
        }
        const double d = std::hypot(poi.x - incident.x, poi.y - incident.y);
        if (best == nullptr || d < best_d) {
          best = &poi;
          best_d = d;
        }
      }
      if (best != nullptr) {
        x = best->x;
        y = best->y;
        z = best->z;
        p.location_source = "poi:" + best->id;
      } else {
        p.location_source = "incident (no " + value + " poi in " + (plan.zone.empty() ? "?" : plan.zone) + ")";
      }
    } else if (kind == "asset") {
      const auto * dev = site.device(value);
      if (dev == nullptr) {
        return failed(plan, "BAD_LOCATION", "角色 " + r.role + " 的設備 " + value + " 不在 devices.csv");
      }
      x = dev->x;
      y = dev->y;
      z = dev->z;
      look = LookAt{dev->x, dev->y, dev->z};
      if (r.platform == "quadruped" && dev->obs_quadruped) {
        x = (*dev->obs_quadruped)[0];
        y = (*dev->obs_quadruped)[1];
        z = 0.0;
      } else if (r.platform == "uav" && dev->obs_uav) {
        x = (*dev->obs_uav)[0];
        y = (*dev->obs_uav)[1];
        z = (*dev->obs_uav)[2];
      }
      p.location_source = "asset:" + value;
    } else if (kind == "zone") {
      const auto * zn = site.zone(value);
      if (zn == nullptr || zn->polygon.empty()) {
        return failed(plan, "BAD_LOCATION", "角色 " + r.role + " 的區域 " + value + " 不存在");
      }
      double sx = 0.0, sy = 0.0;
      const std::size_t n = zn->polygon.size() > 1 ? zn->polygon.size() - 1 : 1;   // 頭尾同一點
      for (std::size_t k = 0; k < n; ++k) {
        sx += zn->polygon[k][0];
        sy += zn->polygon[k][1];
      }
      x = sx / n;
      y = sy / n;
      p.location_source = "zone:" + value;
    } else if (kind == "dock") {
      const auto * dk = site.dock(value);
      if (dk == nullptr) {
        return failed(plan, "BAD_LOCATION", "角色 " + r.role + " 的起降點 " + value + " 不存在");
      }
      x = dk->x;
      y = dk->y;
      z = dk->z;
      p.location_source = "dock:" + value;
    }

    // ---- 2 preflight：限平台的角色，觀察點在禁入區 → 最近的可達點 ----
    // 室內的牆（2026-12-14）：觀察點在牆上或貼著牆也要移開（理由記成「牆」）
    std::string fz = forbiddenZone(site, r.platform, x, y);
    if (fz.empty() && site.walls.wallNear(x, y, options.zone_clearance_m)) {
      fz = "牆";
    }
    if (!fz.empty()) {
      const auto anchor = safeAnchor(site, r.platform, x, y, options.zone_clearance_m);
      if (!anchor) {
        return failed(plan, "BAD_LOCATION", "角色 " + r.role + " 的觀察點在 " + fz + " 裡，30 m 內找不到可達點");
      }
      p.location_source += " -> anchor (" + fmt2((*anchor)[0]) + ", " + fmt2((*anchor)[1]) + ") out of " + fz;
      x = (*anchor)[0];
      y = (*anchor)[1];
    }
    // ---- 2c 站位間距（2026-12-07）：別的進行中任務（occupied）和這一組前面的角色，同平台的站位要隔 station_separation_m。
    //      任務點不同但很近時，兩台在相鄰的目標間反覆避讓、晃動 → 由 Planner 挪開站位；挪不開 → blocked（event_manager 依優先級排先後）
    std::vector<Station> others = options.occupied;
    for (const auto & q : plan.roles) {
      others.push_back(Station{q.platform, q.station_x, q.station_y, plan.event_id + " " + q.role, 0, q.priority});
    }
    const double sep = options.station_separation_m;
    const auto spaced = [&](double sx, double sy) {return sep <= 0.0 || crowdedBy(others, r.platform, sx, sy, sep) == nullptr;};
    const auto block = [&](double sx, double sy) {
        const Station * c = crowdedBy(options.occupied, r.platform, sx, sy, sep);
        if (c != nullptr) {   // 同一組前面的角色擋住的不排先後（整組一起派），只記警告
          p.blocked_by = c->label;
          p.blocked_task = c->task_id;
          p.blocked_priority = c->priority;
        } else {
          plan.warnings.push_back(r.role + "：STATION_CROWDED 站位離同一組的角色不到 " + fmt2(sep) + " m");
        }
      };

    // ---- 2b 站位（2026-11-28）：限平台的角色、第一個 go_to 有 standoff_m → 在目標（看的點）周圍找禁入區外的站位，
    //      寫進 go_to.location（BT 照著站，不再依自己過來的方向往後退）；任務位置（出價用）照舊是觀察點 ----
    std::optional<std::array<double, 2>> stand;
    const double standoff = firstGoToStandoff(r);
    if (standoff > 0.0 && r.platform != "any" && !r.platform.empty()) {
      stand = standPoint(site, r.platform, look.x, look.y, standoff, options.zone_clearance_m, spaced);
      if (!stand) {   // 離別的站位夠遠的找不到：照舊的站位，標記擋住的
        stand = standPoint(site, r.platform, look.x, look.y, standoff, options.zone_clearance_m);
        if (stand) {
          block((*stand)[0], (*stand)[1]);
        }
      }
      if (!stand) {
        return failed(plan, "BAD_LOCATION", "角色 " + r.role + " 在目標旁 " + fmt2(standoff) + "～" +
          fmt2(standoff + 15.0) + " m 內找不到禁入區外的站位");
      }
      p.location_source += " -> stand (" + fmt2((*stand)[0]) + ", " + fmt2((*stand)[1]) + ")";
    } else if (!spaced(x, y)) {
      // 沒有 standoff：站位＝觀察點。往外繞圈找（每 0.5 m、最遠 kStationShiftMax），可以進、離別的站位夠遠
      constexpr double kPi = 3.14159265358979323846;
      bool moved = false;
      for (double rr = kAnchorStep; rr <= kStationShiftMax + 1e-9 && !moved; rr += kAnchorStep) {
        const int n = std::max(8, static_cast<int>(2.0 * kPi * rr / kAnchorStep));
        for (int k = 0; k < n && !moved; ++k) {
          const double a = 2.0 * kPi * k / n;
          const double ox = x + rr * std::cos(a);
          const double oy = y + rr * std::sin(a);
          if ((r.platform.empty() || r.platform == "any" || clearOfZones(site, r.platform, ox, oy, options.zone_clearance_m)) &&
            spaced(ox, oy))
          {
            p.location_source += " -> spaced (" + fmt2(ox) + ", " + fmt2(oy) + ")";
            x = std::round(ox * 100.0) / 100.0;
            y = std::round(oy * 100.0) / 100.0;
            moved = true;
          }
        }
      }
      if (!moved) {
        block(x, y);
      }
    }
    p.x = x;
    p.y = y;
    p.z = z;
    p.station_x = stand ? (*stand)[0] : x;
    p.station_y = stand ? (*stand)[1] : y;
    if (!p.blocked_by.empty()) {
      p.location_source += " (blocked by " + p.blocked_by + ")";
    }

    // ---- 3 steps ----
    std::vector<std::string> actions;
    std::set<int> waits;
    p.spec = roleSpec(*rule, r, stepsJson(r, *rule, subst, true, x, y, z, look, &actions, &waits, stand));
    p.look_x = look.x;
    p.look_y = look.y;
    for (const auto & [a, b] : rule->precedence) {
      if (b == r.role) {
        waits.insert(rule->roleIndex(a));
      }
    }
    for (const int w : waits) {
      if (w >= 0 && w != static_cast<int>(i)) {
        p.precedence |= static_cast<std::uint8_t>(1u << w);
      }
    }

    // ---- 4 檢查：TaskSpec（PLN-2 的前置條件鏈、禁入區、安全距離、天花板也做，2026-12-01）----
    swarm_cbba::ValidateOptions vopt;
    vopt.platform_support_is_error = false;   // 和閘道一樣：平台還沒實作只警告
    vopt.check_preconditions = true;
    vopt.check_zones = true;
    const auto v = swarm_cbba::validateSpec(p.spec, registry, &site, p.platform_code, p.role_index, p.role_count, vopt);
    for (const auto & w : v.warnings) {
      plan.warnings.push_back(r.role + "：" + w.code + " " + w.message + (w.path.empty() ? "" : "（" + w.path + "）"));
    }
    if (!v.ok()) {
      plan.roles.push_back(p);
      return failed(plan, "SPEC_INVALID", "角色 " + r.role + "：" + v.summary());
    }

    // ---- 4 檢查：機隊可行性、續航（swarm_cbba/task_spec_validator，和 /gcs/validate 同一套）----
    std::vector<swarm_cbba::FleetMember> fleet;
    for (auto & m : swarm_cbba::fleetFromRegistry(registry, &site)) {
      if (options.available.empty() ||
        std::find(options.available.begin(), options.available.end(), m.id) != options.available.end())
      {
        fleet.push_back(std::move(m));
      }
    }
    const auto capable = swarm_cbba::capableMembers(registry, fleet, r.platform, r.required_capabilities, actions);
    if (capable.empty()) {
      if (!r.optional) {
        plan.roles.push_back(p);
        return failed(plan, "FLEET_INFEASIBLE", "角色 " + r.role + "：機隊沒有平台、能力、能做的動作都符合的載具");
      }
      plan.warnings.push_back(r.role + "：NO_CAPABLE optional 角色目前沒有能做的載具（閘道會略過）");
    }
    const auto endurance = swarm_cbba::enduranceCheck(registry, capable, x, y, r.service_time_s);
    if (endurance.known && !endurance.ok) {
      plan.warnings.push_back(r.role + "：ENDURANCE 每台能做的載具從起點來回＋作業都超過續航");
    }
    plan.roles.push_back(std::move(p));
  }
  plan.ok = true;
  plan.json = planJson(plan, incident);
  return plan;
}

std::string nearestAsset(const swarm_cbba::Site & site, double x, double y, double max_m)
{
  std::string best;
  double best_d = max_m;
  for (const auto & d : site.devices) {
    const double dist = std::hypot(d.x - x, d.y - y);
    if (dist <= best_d) {
      best_d = dist;
      best = d.id;
    }
  }
  return best;
}

std::vector<std::string> changedRoles(const Plan & before, const Plan & after, double retarget_m)
{
  // TaskSpec 裡 go_to 的座標是填進去的：小位移（≤ retarget_m）不算改，只看去掉座標後的內容
  const auto strip = [](std::string spec) {
      for (std::size_t pos = spec.find("\"location\":{\"x\":"); pos != std::string::npos;
        pos = spec.find("\"location\":{\"x\":", pos))
      {
        const std::size_t end = spec.find('}', pos);
        if (end == std::string::npos) {
          break;
        }
        spec.erase(pos, end - pos + 1);
      }
      return spec;
    };
  std::vector<std::string> out;
  for (const auto & a : after.roles) {
    const auto it = std::find_if(before.roles.begin(), before.roles.end(),
      [&a](const PlannedRole & b) {return b.role == a.role;});
    if (it == before.roles.end()) {
      out.push_back(a.role);
      continue;
    }
    const PlannedRole & b = *it;
    // 任務點移動，或看的目標移動（2026-12-09：front／rear 站在固定觀察點，入侵者走了，原本看的還是派遣時的位置）
    const bool moved = a.retarget && (std::hypot(a.x - b.x, a.y - b.y) > retarget_m ||
      std::hypot(a.look_x - b.look_x, a.look_y - b.look_y) > retarget_m);
    const bool fields = a.platform_code != b.platform_code || a.required_capabilities != b.required_capabilities ||
      a.priority != b.priority || a.optional != b.optional || a.precedence != b.precedence ||
      a.distinct_agent_set != b.distinct_agent_set || a.all_or_nothing != b.all_or_nothing;
    if (moved || fields || strip(a.spec) != strip(b.spec)) {
      out.push_back(a.role);
    }
  }
  return out;
}

}  // namespace swarm_events
