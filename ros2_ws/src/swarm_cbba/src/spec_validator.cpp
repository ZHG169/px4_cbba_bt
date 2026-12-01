#include "swarm_cbba/spec_validator.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <utility>

#include <yaml-cpp/yaml.h>

#include "cbba_core/failure_codes.hpp"
#include "cbba_core/milestones.hpp"

namespace swarm_cbba
{

std::string SpecValidation::summary() const
{
  if (errors.empty()) {
    return {};
  }
  const SpecIssue & e = errors.front();
  std::string out = e.code + "：" + e.message + (e.path.empty() ? "" : "（" + e.path + "）");
  if (errors.size() > 1) {
    out += "，另外還有 " + std::to_string(errors.size() - 1) + " 個錯誤";
  }
  return out;
}

std::string issueLayer(const std::string & code)
{
  static const std::map<std::string, std::string> kLayer = {
    {"UNKNOWN_ACTION", "vocabulary"}, {"ACTION_NOT_OPEN", "vocabulary"}, {"OBJECT_NOT_ALLOWED", "vocabulary"},
    {"UNKNOWN_OBJECT", "vocabulary"}, {"UNKNOWN_LOCATION", "vocabulary"}, {"LOCATION_MISSING", "vocabulary"},
    {"OBJECT_MISSING", "vocabulary"}, {"PLATFORM_NOT_SUPPORTED", "vocabulary"}, {"UNKNOWN_PLATFORM", "vocabulary"},
    {"UNKNOWN_CAPABILITY", "vocabulary"},
    {"PARAM_TYPE", "params"}, {"PARAM_OUT_OF_RANGE", "params"}, {"PARAM_MISSING", "params"},
    {"PARAM_UNKNOWN", "params"}, {"BELOW_SAFETY_DISTANCE", "params"}, {"ABOVE_CEILING", "params"},
    {"PRECONDITION_UNMET", "preconditions"}, {"UAV_NOT_LANDED_AT_END", "preconditions"},
    {"NO_ENTRY_ZONE", "zones"}, {"NO_FLY_ZONE", "zones"}, {"OVERFLY_PERSON", "zones"}, {"UNREACHABLE", "zones"},
    {"ROLE_NO_ROBOT", "fleet"}, {"OPTIONAL_ROLE_NO_ROBOT", "fleet"},
    {"ENDURANCE_EXCEEDED", "endurance"},
    {"HIGH_RISK", "risk"}, {"AUTONOMY_NOT_VERIFIED", "risk"},
    {"TOO_MANY_STEPS", "scale"}, {"TOO_MANY_ROLES", "scale"},
  };
  const auto it = kLayer.find(code);
  return it == kLayer.end() ? "format" : it->second;
}

namespace
{
bool number(const YAML::Node & n, double * out = nullptr)
{
  // 不存在的鍵（loc["x"]）是無效節點：在它上面呼叫 IsScalar() 會丟例外，先擋掉（2026-12-01）
  if (!n || !n.IsScalar()) {
    return false;
  }
  try {
    const double v = n.as<double>();
    if (!std::isfinite(v)) {
      return false;
    }
    if (out != nullptr) {
      *out = v;
    }
    return true;
  } catch (const YAML::Exception &) {
    return false;
  }
}

std::string fmt1(double v)
{
  std::ostringstream os;
  os.setf(std::ios::fixed);
  os.precision(1);
  os << v;
  return os.str();
}

bool boolean(const YAML::Node & n)
{
  if (!n || !n.IsScalar()) {
    return false;
  }
  const std::string s = n.Scalar();
  return s == "true" || s == "false";
}

bool stringScalar(const YAML::Node & n)
{
  // JSON 的字串、數字在 yaml-cpp 都是純量；數字、true/false 當成型別不對
  return n && n.IsScalar() && !number(n) && !boolean(n);
}

class Checker
{
public:
  Checker(const Registry & reg, const Site * site, std::uint8_t platform, std::uint8_t role_index,
    std::uint8_t role_count, const ValidateOptions & options, SpecValidation & out)
  : reg_(reg), site_(site), platform_code_(platform), role_index_(role_index), role_count_(role_count),
    options_(options), out_(out)
  {
    for (const PlatformEntry & p : reg.platforms) {
      if (platform == 0 || p.code == platform) {
        platforms_.push_back(p.name);
      }
    }
  }

  void error(const std::string & code, const std::string & path, const std::string & message)
  {
    out_.errors.push_back(SpecIssue{issueLayer(code), code, path, message});
  }
  void warning(const std::string & code, const std::string & path, const std::string & message)
  {
    out_.warnings.push_back(SpecIssue{issueLayer(code), code, path, message});
  }

  void run(const YAML::Node & root)
  {
    const YAML::Node steps = root["steps"];
    if (!steps || !steps.IsSequence() || steps.size() == 0) {
      error("SCHEMA", "steps", "要有 steps（1 步以上的清單）");
      return;
    }
    if (steps.size() > kMaxSteps) {
      error("TOO_MANY_STEPS", "steps", std::to_string(steps.size()) + " 步，上限 " + std::to_string(kMaxSteps));
    }
    for (std::size_t i = 0; i < steps.size(); ++i) {
      step(steps[i], "steps[" + std::to_string(i) + "]");
    }
    if (options_.check_preconditions && chain_ok_) {
      preconditionChain();
    }
    conditions(root);
    reportPolicy(root["report_policy"]);
    if (const YAML::Node t = root["timeout_s"]) {
      double v = 0.0;
      if (!number(t, &v) || v <= 0.0 || v > kMaxTaskTimeout) {
        error("BAD_TIMEOUT", "timeout_s", "要是 0～" + std::to_string(static_cast<int>(kMaxTaskTimeout)) + " 秒（不含 0）");
      }
    }
    if (const YAML::Node notes = root["safety_notes"]) {
      bool ok = notes.IsSequence();
      for (std::size_t i = 0; ok && i < notes.size(); ++i) {
        ok = stringScalar(notes[i]);
      }
      if (!ok) {
        error("SCHEMA", "safety_notes", "要是字串清單");
      }
    }
  }

private:
  void step(const YAML::Node & s, const std::string & at)
  {
    if (!s.IsMap()) {
      error("SCHEMA", at, "每一步要是物件");
      return;
    }
    const YAML::Node a = s["action"];
    if (!a || !stringScalar(a) || a.Scalar().empty()) {
      error("SCHEMA", at + ".action", "要有 action");
      chain_ok_ = false;
      return;
    }
    const std::string name = a.Scalar();
    const ActionEntry * action = reg_.action(name);
    if (action == nullptr) {
      error("UNKNOWN_ACTION", at + ".action", "不認得的動作 " + name + "（不在 actions.yaml）");
      chain_ok_ = false;
      return;
    }
    if (action->cls != "plannable" || action->status != "open") {
      error("ACTION_NOT_OPEN", at + ".action", name + " 不是可規劃且開放的動作（class " + action->cls + "、status " +
        action->status + "）");
      chain_ok_ = false;
      return;
    }
    chain_.push_back({at, action});
    effects_.insert(action->effects.begin(), action->effects.end());
    platform(*action, at);
    location(*action, s["location"], at + ".location");
    object(*action, s["object"], at + ".object");
    params(*action, s["params"], at + ".params");
    waitFor(s["wait_for"], at + ".wait_for");
    if (const YAML::Node sync = s["sync"]) {
      if (!stringScalar(sync) || sync.Scalar().empty()) {
        error("BAD_WAIT_FOR", at + ".sync", "sync 要是非空的會合點名稱");
      }
    }
    if (action->risk == "high") {
      out_.high_risk_actions.push_back(name);
    }
    if (options_.check_zones && site_ != nullptr) {
      zones(*action, s, at);
      safetyDistance(*action, s, at);
      ceiling(*action, s, at);
    }
  }

  // ---- PLN-2 補的層（2026-12-01）----

  // 這個動作在哪些候選平台有實作（not_started 不算）
  std::vector<std::string> candidates(const ActionEntry & action) const
  {
    std::vector<std::string> out;
    for (const std::string & p : platforms_) {
      const ActionImpl * impl = action.implementation(p);
      if (impl != nullptr && impl->autonomy != "not_started") {
        out.push_back(p);
      }
    }
    return out;
  }

  // 依平台的檢查結果：平台指定了（或全部候選都不行）→ 錯誤；只有部分候選不行 → 警告（由各台出價決定）
  void perPlatform(const std::string & code, const std::string & path,
    const std::map<std::string, std::string> & failures, std::size_t candidate_count, bool force_warning = false)
  {
    if (failures.empty()) {
      return;
    }
    std::string msg;
    for (const auto & [p, m] : failures) {
      msg += (msg.empty() ? "" : "；") + p + "：" + m;
    }
    if (!force_warning && (platform_code_ != 0 || failures.size() >= candidate_count)) {
      error(code, path, msg);
    } else {
      warning(code, path, msg + (force_warning ? "" : "（其他平台可以，由各台出價決定）"));
    }
  }

  struct Place
  {
    bool point{false};
    double x{0.0}, y{0.0};
    const Zone * zone{nullptr};   // {zone: id} 的參照
  };

  std::optional<Place> resolve(const YAML::Node & loc) const
  {
    if (!loc || !loc.IsMap()) {
      return std::nullopt;
    }
    Place p;
    const auto str = [&](const char * key) -> std::string {
        return loc[key] && loc[key].IsScalar() ? loc[key].Scalar() : std::string();
      };
    if (number(loc["x"], &p.x) && number(loc["y"], &p.y)) {
      p.point = true;
    } else if (!str("poi").empty()) {
      const auto it = std::find_if(site_->pois.begin(), site_->pois.end(),
          [&](const Poi & q) {return q.id == str("poi");});
      if (it == site_->pois.end()) {
        return std::nullopt;
      }
      p = Place{true, it->x, it->y, nullptr};
    } else if (!str("asset").empty()) {
      const Device * d = site_->device(str("asset"));
      if (d == nullptr) {
        return std::nullopt;
      }
      p = Place{true, d->x, d->y, nullptr};
    } else if (!str("dock").empty()) {
      const Dock * d = site_->dock(str("dock"));
      if (d == nullptr) {
        return std::nullopt;
      }
      p = Place{true, d->x, d->y, nullptr};
    } else if (!str("zone").empty()) {
      p.zone = site_->zone(str("zone"));
      if (p.zone == nullptr) {
        return std::nullopt;
      }
    } else {
      return std::nullopt;
    }
    return p;
  }

  // 這個平台不能進的區域（點在裡面，或參照的就是它）；沒有 → 空字串
  std::string forbidden(const Place & place, const std::string & platform) const
  {
    const auto banned = [&](const Zone & z) {
        return std::find(z.no_entry.begin(), z.no_entry.end(), platform) != z.no_entry.end();
      };
    if (place.zone != nullptr) {
      return banned(*place.zone) ? place.zone->id : std::string();
    }
    for (const Zone & z : site_->zones) {
      if (banned(z) && z.contains(place.x, place.y)) {
        return z.id;
      }
    }
    return {};
  }

  void zones(const ActionEntry & action, const YAML::Node & s, const std::string & at)
  {
    // 只看「要移動到的地方」：go_to 的 location、patrol 的航點與區域。inspect、track 的 location 是要看的目標
    // （例如狗站在禁區外看高壓區裡的設備），不檢查
    std::vector<std::pair<std::string, Place>> places;
    if (action.name == "go_to") {
      if (const auto p = resolve(s["location"])) {
        places.push_back({at + ".location", *p});
      }
    } else if (action.name == "patrol") {
      const YAML::Node ps = s["params"];
      const YAML::Node wps = ps && ps.IsMap() ? ps["waypoints"] : YAML::Node();
      for (std::size_t i = 0; wps && wps.IsSequence() && i < wps.size(); ++i) {
        const YAML::Node w = wps[i];
        Place p;
        p.point = (w.IsSequence() && w.size() >= 2 && number(w[0], &p.x) && number(w[1], &p.y)) ||
          (w.IsMap() && number(w["x"], &p.x) && number(w["y"], &p.y));
        if (p.point) {
          places.push_back({at + ".params.waypoints[" + std::to_string(i) + "]", p});
        }
      }
      const YAML::Node area = ps && ps.IsMap() ? ps["area"] : YAML::Node();
      if (area && area.IsScalar()) {
        if (const Zone * z = site_->zone(area.Scalar())) {
          places.push_back({at + ".params.area", Place{false, 0.0, 0.0, z}});
        }
      }
    } else {
      return;
    }
    // 平台指定了：禁區看的是平台本身（實作還沒做的另外報 PLATFORM_NOT_SUPPORTED）；不限平台：只看有實作、能出價的
    const auto cands = platform_code_ != 0 ? platforms_ : candidates(action);
    for (const auto & [path, place] : places) {
      std::map<std::string, std::string> failures;
      for (const std::string & p : cands) {
        const std::string z = forbidden(place, p);
        if (!z.empty()) {
          failures[p] = "在 " + z + " 裡（這個平台的禁入區）";
        }
      }
      // 錯誤碼：只有 UAV 不行 → 禁飛；其他 → 禁入
      const bool uav_only = failures.size() == 1 && failures.count("uav") == 1;
      perPlatform(uav_only ? "NO_FLY_ZONE" : "NO_ENTRY_ZONE", path, failures, cands.size());
    }
  }

  void safetyDistance(const ActionEntry & action, const YAML::Node & s, const std::string & at)
  {
    const YAML::Node obj = s["object"];
    if (!obj || !stringScalar(obj)) {
      return;
    }
    const ActionParam * param = action.param("standoff_m");
    if (param == nullptr) {
      param = action.param("distance_m");
    }
    if (param == nullptr) {
      return;
    }
    const YAML::Node ps = s["params"];
    double value = 0.0;
    bool explicit_value = false;
    if (ps && ps.IsMap() && ps[param->name]) {
      if (!number(ps[param->name], &value)) {
        return;   // 型別錯誤 params 層已經報過
      }
      explicit_value = true;
    } else if (param->has_default) {
      try {
        value = std::stod(param->default_value);
      } catch (const std::exception &) {
        return;
      }
    } else {
      return;   // 沒寫、也沒有預設：由執行端決定
    }
    const std::string text = obj.Scalar();
    const std::string cls = text.substr(0, text.find(':'));
    const ObjectClass * oc = reg_.objectClass(cls);
    if (oc == nullptr) {
      return;
    }
    const Device * dev = oc->safety_per_instance ? site_->device(text) : nullptr;
    const auto cands = candidates(action);
    std::map<std::string, std::string> failures;
    for (const std::string & p : cands) {
      std::optional<double> need;
      if (oc->safety_per_instance) {
        if (dev != nullptr) {
          need = p == "uav" ? dev->safety_uav_m : (p == "quadruped" ? dev->safety_quadruped_m : std::nullopt);
        }
      } else if (const auto it = oc->safety_distance_m.find(p); it != oc->safety_distance_m.end()) {
        need = it->second;
      }
      if (need && value < *need) {
        failures[p] = param->name + " " + fmt1(value) + " m 小於 " + text + " 的安全距離 " + fmt1(*need) + " m" +
          (explicit_value ? "" : "（沒寫，用預設值）");
      }
    }
    perPlatform("BELOW_SAFETY_DISTANCE", at + ".params." + param->name, failures, cands.size(), !explicit_value);
  }

  void ceiling(const ActionEntry & action, const YAML::Node & s, const std::string & at)
  {
    const YAML::Node ps = s["params"];
    double alt = 0.0;
    if (!ps || !ps.IsMap() || !ps["altitude_m"] || !number(ps["altitude_m"], &alt)) {
      return;
    }
    const auto cands = candidates(action);
    if (std::find(cands.begin(), cands.end(), "uav") == cands.end()) {
      return;
    }
    // 機隊的上限：所有 UAV 都有 max_altitude_m 時取最大的（有一台沒寫 = 不限）。用 double＋旗標，不用 optional
    // （GCC 對 lambda 裡的 optional 誤報 -Wmaybe-uninitialized）
    bool any_uav = false;
    bool unlimited = false;
    double fleet_max = 0.0;
    for (const RobotEntry & r : reg_.robots) {
      if (r.platform != "uav") {
        continue;
      }
      any_uav = true;
      if (!r.limits.max_altitude_m) {
        unlimited = true;
      } else {
        fleet_max = std::max(fleet_max, *r.limits.max_altitude_m);
      }
    }
    bool has_limit = any_uav && !unlimited;
    double limit = fleet_max;
    std::string why = "機隊的 max_altitude_m";
    if (const auto place = resolve(s["location"])) {
      const auto lower = [&](const Zone & z) {
          if (z.ceiling_m && (!has_limit || *z.ceiling_m < limit)) {
            has_limit = true;
            limit = *z.ceiling_m;
            why = "區域 " + z.id + " 的天花板";
          }
        };
      if (place->zone != nullptr) {
        lower(*place->zone);
      } else {
        for (const Zone & z : site_->zones) {
          if (z.contains(place->x, place->y)) {
            lower(z);
          }
        }
      }
    }
    if (has_limit && alt > limit) {
      std::map<std::string, std::string> failures{
        {"uav", "altitude_m " + fmt1(alt) + " m 高於" + why + " " + fmt1(limit) + " m"}};
      perPlatform("ABOVE_CEILING", at + ".params.altitude_m", failures, cands.size());
    }
  }

  // 前置條件鏈：每個候選平台從起始狀態一步一步推（平台內部動作由 adapter 自動補的只有 takeoff）
  void preconditionChain()
  {
    std::vector<std::string> cands;
    for (const std::string & p : platforms_) {
      const bool all = std::all_of(chain_.begin(), chain_.end(), [&](const auto & st) {
            const ActionImpl * impl = st.second->implementation(p);
            return impl != nullptr && impl->autonomy != "not_started";
          });
      if (all) {
        cands.push_back(p);
      }
    }
    std::map<std::string, std::string> unmet;      // 平台 → 第一個缺的
    std::string unmet_path;
    std::map<std::string, std::string> not_landed;
    for (const std::string & p : cands) {
      std::set<std::string> state;
      if (p == "uav") {
        state.insert("landed");
      }
      const ActionEntry * takeoff = reg_.action("takeoff");
      const bool auto_takeoff = takeoff != nullptr && takeoff->implementation(p) != nullptr;
      const auto add = [&state](const std::string & c) {
          state.insert(c);
          if (c == "airborne") {
            state.erase("landed");
          } else if (c == "landed") {
            state.erase("airborne");
          }
        };
      bool failed = false;
      for (const auto & [at, action] : chain_) {
        const ActionImpl * impl = action->implementation(p);
        std::vector<std::string> need = action->preconditions;
        need.insert(need.end(), impl->extra_preconditions.begin(), impl->extra_preconditions.end());
        for (const std::string & c : need) {
          if (state.count(c) > 0) {
            continue;
          }
          if (c == "airborne" && state.count("landed") > 0 && auto_takeoff) {
            add("airborne");   // adapter 依平台狀態機自動起飛
            continue;
          }
          unmet[p] = action->name + " 要先有 " + c + (c == "at_location" ? "（前面加一步 go_to）" : "") +
            "，前面沒有一步會產生";
          if (unmet_path.empty()) {
            unmet_path = at;
          }
          failed = true;
          break;
        }
        if (failed) {
          break;
        }
        for (const std::string & c : action->clears) {
          state.erase(c);
        }
        for (const std::string & c : action->effects) {
          add(c);
        }
        for (const std::string & c : impl->extra_effects) {
          add(c);
        }
      }
      if (!failed && p == "uav" && state.count("landed") == 0) {
        not_landed[p] = "最後一步之後還在空中（2-1b：UAV 的任務要結束在 landed，最後加 return_to_dock）";
      }
    }
    perPlatform("PRECONDITION_UNMET", unmet_path, unmet, cands.size());
    perPlatform("UAV_NOT_LANDED_AT_END", "steps", not_landed, cands.size(), !options_.uav_must_land_at_end);
  }

  void platform(const ActionEntry & action, const std::string & at)
  {
    bool any = false;
    for (const std::string & p : platforms_) {
      const ActionImpl * impl = action.implementation(p);
      if (impl == nullptr || impl->autonomy == "not_started") {
        continue;
      }
      any = true;
      for (const std::string & e : impl->extra_effects) {
        effects_.insert(e);
      }
      if (impl->autonomy != "field_verified" &&
        std::find(out_.unverified_actions.begin(), out_.unverified_actions.end(), action.name) ==
        out_.unverified_actions.end())
      {
        out_.unverified_actions.push_back(action.name);
      }
    }
    if (!any) {
      std::string list;
      for (const std::string & p : platforms_) {
        list += (list.empty() ? "" : "、") + p;
      }
      const std::string msg = action.name + " 在 " + (list.empty() ? "（沒有平台）" : list) +
        " 還沒有實作（actions.yaml 的 implementations；not_started 不算）";
      if (options_.platform_support_is_error) {
        error("PLATFORM_NOT_SUPPORTED", at + ".action", msg);
      } else {
        warning("PLATFORM_NOT_SUPPORTED", at + ".action", msg + "：照收，由各台能做的動作（註冊表推導）決定能不能出價");
      }
    }
  }

  void location(const ActionEntry & action, const YAML::Node & loc, const std::string & at)
  {
    if (!loc) {
      if (action.location == "required") {
        error("LOCATION_MISSING", at, action.name + " 要給 location");
      }
      return;
    }
    if (action.location == "none") {
      warning("PARAM_UNKNOWN", at, action.name + " 不用 location（會被忽略）");
      return;
    }
    if (loc.IsScalar()) {
      error("UNKNOWN_LOCATION", at, "location 是字串「" + loc.Scalar() + "」：範本的代換（{incident.zone} 等）要在注入前做完");
      return;
    }
    if (!loc.IsMap()) {
      error("UNKNOWN_LOCATION", at, "location 要是物件");
      return;
    }
    const auto ref = [&](const char * key) -> std::optional<std::string> {
        const YAML::Node v = loc[key];
        if (!v) {
          return std::nullopt;
        }
        return v.IsScalar() ? v.Scalar() : std::string();
      };
    if (const auto zone = ref("zone"); zone && !loc["x"]) {
      if (site_ != nullptr && site_->zone(*zone) == nullptr) {
        error("UNKNOWN_LOCATION", at + ".zone", "區域 " + *zone + " 不在 zones.geojson");
      }
      return;
    }
    if (const auto poi = ref("poi")) {
      if (site_ != nullptr && std::none_of(site_->pois.begin(), site_->pois.end(),
        [&](const Poi & p) {return p.id == *poi;}))
      {
        error("UNKNOWN_LOCATION", at + ".poi", "觀察點 " + *poi + " 不在 pois.csv");
      }
      return;
    }
    if (const auto asset = ref("asset")) {
      if (site_ != nullptr && site_->device(*asset) == nullptr) {
        error("UNKNOWN_LOCATION", at + ".asset", "設備 " + *asset + " 不在 devices.csv");
      }
      return;
    }
    if (const auto dock = ref("dock")) {
      if (site_ != nullptr && site_->dock(*dock) == nullptr) {
        error("UNKNOWN_LOCATION", at + ".dock", dock->empty() ? "dock 要是字串" : "起降點 " + *dock + " 不在 docks.csv");
      }
      return;
    }
    if (!number(loc["x"]) || !number(loc["y"]) || (loc["z"] && !number(loc["z"]))) {
      error("UNKNOWN_LOCATION", at, "location 要是 {zone}、{poi}、{asset}、{dock} 或 {x, y[, z]}");
    }
  }

  void object(const ActionEntry & action, const YAML::Node & obj, const std::string & at)
  {
    if (!obj) {
      if (action.object == "required") {
        error("OBJECT_MISSING", at, action.name + " 要給 object");
      }
      return;
    }
    if (!stringScalar(obj) || obj.Scalar().empty()) {
      error("SCHEMA", at, "object 要是「類別」或「類別:實例」");
      return;
    }
    if (action.object == "none") {
      warning("PARAM_UNKNOWN", at, action.name + " 不用 object（會被忽略）");
      return;
    }
    const std::string text = obj.Scalar();
    const auto colon = text.find(':');
    const std::string cls = text.substr(0, colon);
    if (std::find(action.objects.begin(), action.objects.end(), cls) == action.objects.end()) {
      error("OBJECT_NOT_ALLOWED", at, action.name + " 不能用在 " + cls + "（actions.yaml 的 objects）");
      return;
    }
    const ObjectClass * oc = reg_.objectClass(cls);
    if (colon != std::string::npos && site_ != nullptr && oc != nullptr &&
      std::find(oc->locate.begin(), oc->locate.end(), "asset") != oc->locate.end() && site_->device(text) == nullptr)
    {
      error("UNKNOWN_OBJECT", at, "設備 " + text + " 不在 devices.csv");
    }
  }

  void params(const ActionEntry & action, const YAML::Node & ps, const std::string & at)
  {
    if (ps && !ps.IsMap()) {
      error("PARAM_TYPE", at, "params 要是物件");
      return;
    }
    for (const ActionParam & p : action.params) {
      if (p.required && (!ps || !ps[p.name])) {
        error("PARAM_MISSING", at + "." + p.name, action.name + " 要給 " + p.name);
      }
    }
    if (!ps) {
      return;
    }
    for (const auto & kv : ps) {
      const std::string key = kv.first.as<std::string>();
      const std::string path = at + "." + key;
      const ActionParam * p = action.param(key);
      if (p == nullptr) {
        warning("PARAM_UNKNOWN", path, action.name + " 沒有參數 " + key + "（actions.yaml；BT 可能還在用舊名稱）");
        continue;
      }
      param(*p, kv.second, path, action.name);
    }
  }

  void param(const ActionParam & p, const YAML::Node & v, const std::string & path, const std::string & action)
  {
    const std::string what = action + " 的 " + p.name;
    double x = 0.0;
    if (p.type == "float" || p.type == "int") {
      if (!number(v, &x) || (p.type == "int" && x != std::floor(x))) {
        error("PARAM_TYPE", path, what + " 要是" + (p.type == "int" ? "整數" : "數字"));
        return;
      }
      if ((p.min && x < *p.min) || (p.max && x > *p.max)) {
        error("PARAM_OUT_OF_RANGE", path, what + " 是 " + v.Scalar() + "，範圍 " +
          (p.min ? std::to_string(*p.min) : std::string("-∞")) + "～" + (p.max ? std::to_string(*p.max) : std::string("∞")));
      }
    } else if (p.type == "bool") {
      if (!boolean(v)) {
        error("PARAM_TYPE", path, what + " 要是 true／false");
      }
    } else if (p.type == "string") {
      if (!stringScalar(v)) {
        error("PARAM_TYPE", path, what + " 要是字串");
      }
    } else if (p.type == "enum") {
      if (!v.IsScalar() || std::find(p.values.begin(), p.values.end(), v.Scalar()) == p.values.end()) {
        std::string values;
        for (const std::string & s : p.values) {
          values += (values.empty() ? "" : "、") + s;
        }
        error("PARAM_OUT_OF_RANGE", path, what + " 要是 " + values + " 之一");
      }
    } else if (p.type == "string_list") {
      bool ok = v.IsSequence();
      for (std::size_t i = 0; ok && i < v.size(); ++i) {
        ok = stringScalar(v[i]);
      }
      if (!ok) {
        error("PARAM_TYPE", path, what + " 要是字串清單");
      }
    } else if (p.type == "waypoints") {
      bool ok = v.IsSequence() && v.size() > 0;
      for (std::size_t i = 0; ok && i < v.size(); ++i) {
        const YAML::Node w = v[i];
        ok = (w.IsSequence() && (w.size() == 2 || w.size() == 3) && number(w[0]) && number(w[1])) ||
          (w.IsMap() && number(w["x"]) && number(w["y"]));
      }
      if (!ok) {
        error("PARAM_TYPE", path, what + " 要是航點清單（[x, y] 或 {x, y}）");
      }
    } else if (p.type == "bbox") {
      bool ok = v.IsSequence() && v.size() == 4;
      for (std::size_t i = 0; ok && i < 4; ++i) {
        ok = number(v[i]);
      }
      if (!ok) {
        error("PARAM_TYPE", path, what + " 要是 [x, y, w, h]");
      }
    }
  }

  void waitFor(const YAML::Node & w, const std::string & at)
  {
    if (!w) {
      return;
    }
    if (!w.IsSequence()) {
      error("BAD_WAIT_FOR", at, "wait_for 要是清單");
      return;
    }
    for (std::size_t i = 0; i < w.size(); ++i) {
      const std::string path = at + "[" + std::to_string(i) + "]";
      double role = -1.0;
      if (!w[i].IsMap() || !number(w[i]["role_index"], &role) || role != std::floor(role)) {
        error("BAD_WAIT_FOR", path, "要有整數的 role_index");
        continue;
      }
      if (role_count_ == 0) {
        error("BAD_WAIT_FOR", path, "單獨任務不能 wait_for 別的角色");
      } else if (role < 0 || role >= role_count_ || role == role_index_) {
        error("BAD_WAIT_FOR", path, "role_index " + std::to_string(static_cast<int>(role)) + " 要是同組的其他角色（0～" +
          std::to_string(role_count_ - 1) + "，不是自己 " + std::to_string(role_index_) + "）");
      }
      const YAML::Node m = w[i]["milestone"];
      if (m && (!m.IsScalar() || !cbba_core::milestoneFromName(m.Scalar()))) {
        error("BAD_WAIT_FOR", path + ".milestone", "不認得的里程碑 " + (m.IsScalar() ? m.Scalar() : std::string("?")));
      }
    }
  }

  void reportPolicy(const YAML::Node & rp)
  {
    if (!rp) {
      return;
    }
    if (!rp.IsMap()) {
      error("BAD_REPORT_POLICY", "report_policy", "要是物件");
      return;
    }
    std::set<std::string> findings;
    for (const ObjectClass & c : reg_.object_classes) {
      findings.insert(c.findings.begin(), c.findings.end());
    }
    for (const auto & kv : rp) {
      const std::string key = kv.first.as<std::string>();
      const std::string at = "report_policy." + key;
      const YAML::Node v = kv.second;
      double x = 0.0;
      if (key == "stream") {
        if (!boolean(v)) {
          error("BAD_REPORT_POLICY", at, "要是 true／false");
        }
      } else if (key == "snapshot_period_s") {
        if (!number(v, &x) || x < 0.0 || x > 3600.0) {
          error("BAD_REPORT_POLICY", at, "要是 0～3600 秒（0 = 不定期拍）");
        }
      } else if (key == "channels" || key == "required_findings") {
        bool ok = v.IsSequence();
        for (std::size_t i = 0; ok && i < v.size(); ++i) {
          ok = stringScalar(v[i]);
          if (ok && key == "channels" && v[i].Scalar() != "gcs" && v[i].Scalar() != "vms" && v[i].Scalar() != "operator") {
            error("BAD_REPORT_POLICY", at + "[" + std::to_string(i) + "]", "回寫頻道要是 gcs、vms、operator");
          }
          if (ok && key == "required_findings" && findings.count(v[i].Scalar()) == 0) {
            error("BAD_REPORT_POLICY", at + "[" + std::to_string(i) + "]", "不認得的 findings " + v[i].Scalar() +
              "（objects.yaml 的 findings）");
          }
        }
        if (!ok) {
          error("BAD_REPORT_POLICY", at, "要是字串清單");
        }
      } else {
        error("BAD_REPORT_POLICY", at, "不認得的鍵（stream、snapshot_period_s、channels、required_findings）");
      }
    }
  }

  void conditions(const YAML::Node & root)
  {
    if (const YAML::Node sc = root["success_criteria"]) {
      if (!sc.IsSequence()) {
        error("BAD_CONDITION", "success_criteria", "要是清單");
      } else {
        for (std::size_t i = 0; i < sc.size(); ++i) {
          const std::string at = "success_criteria[" + std::to_string(i) + "]";
          if (!sc[i].IsMap() || sc[i].size() != 1 || !sc[i]["effect"] || !sc[i]["effect"].IsScalar()) {
            error("BAD_CONDITION", at, "每個成功條件是 {\"effect\": 名稱}");
            continue;
          }
          const std::string e = sc[i]["effect"].Scalar();
          const bool known = std::any_of(reg_.conditions.begin(), reg_.conditions.end(),
              [&](const ConditionEntry & c) {return c.name == e;});
          if (!known) {
            error("BAD_CONDITION", at + ".effect", "不認得的條件 " + e + "（actions.yaml 的 conditions）");
          } else if (effects_.count(e) == 0) {
            error("BAD_CONDITION", at + ".effect", "沒有任何一步會產生 " + e + "（動作的 effects）：永遠不會成功");
          }
        }
      }
    }
    if (const YAML::Node ac = root["abort_conditions"]) {
      if (!ac.IsSequence()) {
        error("BAD_CONDITION", "abort_conditions", "要是清單");
        return;
      }
      for (std::size_t i = 0; i < ac.size(); ++i) {
        const std::string at = "abort_conditions[" + std::to_string(i) + "]";
        const YAML::Node c = ac[i];
        if (!c.IsMap() || c.size() != 1) {
          error("BAD_CONDITION", at, "每個中止條件剛好一個鍵：failure_code、battery_below_pct、elapsed_s、zone_entered");
          continue;
        }
        double v = 0.0;
        if (const YAML::Node f = c["failure_code"]) {
          if (!f.IsScalar() || !cbba_core::failureCodeInfo(f.Scalar())) {
            error("BAD_CONDITION", at + ".failure_code", "要是 8 個 E_* 之一");
          }
        } else if (const YAML::Node b = c["battery_below_pct"]) {
          if (!number(b, &v) || v < 0.0 || v > 100.0) {
            error("BAD_CONDITION", at + ".battery_below_pct", "要是 0～100");
          }
        } else if (const YAML::Node e = c["elapsed_s"]) {
          if (!number(e, &v) || v <= 0.0) {
            error("BAD_CONDITION", at + ".elapsed_s", "要 > 0");
          }
        } else if (const YAML::Node z = c["zone_entered"]) {
          if (!z.IsScalar() || (site_ != nullptr && site_->zone(z.Scalar()) == nullptr)) {
            error("BAD_CONDITION", at + ".zone_entered", "區域不在 zones.geojson");
          }
        } else {
          error("BAD_CONDITION", at, "不認得的中止條件（failure_code、battery_below_pct、elapsed_s、zone_entered）");
        }
      }
    }
  }

  const Registry & reg_;
  const Site * site_;
  std::uint8_t platform_code_;
  std::uint8_t role_index_;
  std::uint8_t role_count_;
  ValidateOptions options_;
  SpecValidation & out_;
  std::vector<std::string> platforms_;
  std::set<std::string> effects_;   // 這些步驟會產生的效果（success_criteria 要有人產生）
  std::vector<std::pair<std::string, const ActionEntry *>> chain_;   // 前置條件鏈：每一步的路徑與動作
  bool chain_ok_{true};             // 有不認得、不開放的動作時不推（錯誤已經報過）
};
}  // namespace

SpecValidation validateSpec(const std::string & spec, const Registry & registry, const Site * site,
  std::uint8_t platform, std::uint8_t role_index, std::uint8_t role_count, const ValidateOptions & options)
{
  SpecValidation out;
  if (spec.empty()) {
    return out;
  }
  YAML::Node root;
  try {
    root = YAML::Load(spec);
  } catch (const YAML::Exception & e) {
    out.errors.push_back(SpecIssue{"format", "SCHEMA", "", std::string("不是合法的 JSON：") + e.what()});
    return out;
  }
  if (!root.IsMap()) {
    out.errors.push_back(SpecIssue{"format", "SCHEMA", "", "spec 要是 JSON 物件"});
    return out;
  }
  Checker(registry, site, platform, role_index, role_count, options, out).run(root);
  return out;
}

ReportPolicy specReportPolicy(const std::string & spec)
{
  ReportPolicy out;
  if (spec.empty()) {
    return out;
  }
  try {
    const YAML::Node root = YAML::Load(spec);
    const YAML::Node rp = root.IsMap() ? root["report_policy"] : YAML::Node();
    if (!rp || !rp.IsMap()) {
      return out;
    }
    out.stream = rp["stream"] && boolean(rp["stream"]) && rp["stream"].Scalar() == "true";
    double v = 0.0;
    if (rp["snapshot_period_s"] && number(rp["snapshot_period_s"], &v)) {
      out.snapshot_period_s = v;
    }
    for (const char * key : {"channels", "required_findings"}) {
      const YAML::Node list = rp[key];
      if (!list || !list.IsSequence()) {
        continue;
      }
      for (std::size_t i = 0; i < list.size(); ++i) {
        if (list[i].IsScalar()) {
          (std::string(key) == "channels" ? out.channels : out.required_findings).push_back(list[i].Scalar());
        }
      }
    }
  } catch (const YAML::Exception &) {
  }
  return out;
}

std::optional<double> specTimeout(const std::string & spec)
{
  if (spec.empty()) {
    return std::nullopt;
  }
  try {
    const YAML::Node root = YAML::Load(spec);
    double v = 0.0;
    if (root.IsMap() && root["timeout_s"] && number(root["timeout_s"], &v) && v > 0.0) {
      return v;
    }
  } catch (const YAML::Exception &) {
  }
  return std::nullopt;
}

}  // namespace swarm_cbba
