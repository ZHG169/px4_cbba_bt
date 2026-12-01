#include "swarm_cbba/task_spec_validator.hpp"

#include <algorithm>
#include <cmath>
#include <map>

#include <yaml-cpp/yaml.h>

#include "cbba_core/task_meta.hpp"

namespace swarm_cbba
{

const std::vector<std::string> & validationLayers()
{
  static const std::vector<std::string> kLayers = {
    "format", "vocabulary", "params", "preconditions", "zones", "fleet", "endurance", "risk", "scale"};
  return kLayers;
}

namespace
{
bool number(const YAML::Node & n, double * out = nullptr)
{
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

bool boolean(const YAML::Node & n)
{
  return n && n.IsScalar() && (n.Scalar() == "true" || n.Scalar() == "false");
}

bool text(const YAML::Node & n)
{
  return n && n.IsScalar() && !number(n) && !boolean(n);
}

bool contains(const std::vector<std::string> & list, const std::string & s)
{
  return std::find(list.begin(), list.end(), s) != list.end();
}

std::optional<std::array<double, 2>> homeOf(const RobotEntry & robot, const Site * site)
{
  if (site == nullptr) {
    return std::nullopt;
  }
  for (const auto * list : {&robot.limits.landing_pads, &robot.limits.docks}) {
    for (const std::string & id : *list) {
      if (const Dock * d = site->dock(id)) {
        return std::array<double, 2>{d->x, d->y};
      }
    }
  }
  return std::nullopt;
}

// 角色的位置（續航用）：observe_pose、展開器的 position、或第一個有 location 的 step；區域用頂點的平均
std::optional<std::array<double, 2>> placeOf(const YAML::Node & loc, const Site * site)
{
  if (!loc || !loc.IsMap()) {
    return std::nullopt;
  }
  double x = 0.0;
  double y = 0.0;
  if (number(loc["x"], &x) && number(loc["y"], &y)) {
    return std::array<double, 2>{x, y};
  }
  if (site == nullptr) {
    return std::nullopt;
  }
  const auto str = [&](const char * key) {
      return loc[key] && loc[key].IsScalar() ? loc[key].Scalar() : std::string();
    };
  if (!str("poi").empty()) {
    for (const Poi & p : site->pois) {
      if (p.id == str("poi")) {
        return std::array<double, 2>{p.x, p.y};
      }
    }
  } else if (!str("asset").empty()) {
    if (const Device * d = site->device(str("asset"))) {
      return std::array<double, 2>{d->x, d->y};
    }
  } else if (!str("dock").empty()) {
    if (const Dock * d = site->dock(str("dock"))) {
      return std::array<double, 2>{d->x, d->y};
    }
  } else if (!str("zone").empty()) {
    if (const Zone * z = site->zone(str("zone")); z != nullptr && z->polygon.size() > 1) {
      double sx = 0.0;
      double sy = 0.0;
      const std::size_t n = z->polygon.size() - 1;   // 頭尾同一點
      for (std::size_t i = 0; i < n; ++i) {
        sx += z->polygon[i][0];
        sy += z->polygon[i][1];
      }
      return std::array<double, 2>{sx / n, sy / n};
    }
  }
  return std::nullopt;
}

std::string issueJson(const SpecIssue & i)
{
  return "{\"layer\":" + cbba_core::jsonString(i.layer) + ",\"code\":" + cbba_core::jsonString(i.code) +
         ",\"path\":" + cbba_core::jsonString(i.path) + ",\"message\":" + cbba_core::jsonString(i.message) + "}";
}

class GroupChecker
{
public:
  GroupChecker(const Registry & reg, const Site * site, const std::vector<FleetMember> & fleet,
    const GroupValidateOptions & options, GroupValidation & out)
  : reg_(reg), site_(site), fleet_(fleet), options_(options), out_(out) {}

  void run(const YAML::Node & root)
  {
    if (!root.IsMap()) {
      error("SCHEMA", "", "TaskSpec 要是 JSON 物件");
      return;
    }
    top(root);
    const YAML::Node roles = root["roles"];
    if (!roles || !roles.IsSequence() || roles.size() == 0) {
      error("SCHEMA", "roles", "要有 roles（1 個以上角色的清單）");
      return;
    }
    if (roles.size() > options_.max_roles) {
      error("TOO_MANY_ROLES", "roles", std::to_string(roles.size()) + " 個角色，上限 " +
        std::to_string(options_.max_roles));
    }
    std::vector<std::string> names;
    for (std::size_t i = 0; i < roles.size(); ++i) {
      const YAML::Node r = roles[i];
      names.push_back(r.IsMap() && text(r["role"]) ? r["role"].Scalar() : std::string());
    }
    for (std::size_t i = 0; i < roles.size(); ++i) {
      role(roles[i], i, roles.size(), names);
    }
    coupling(root["coupling"], names);
    if (root["requires_approval"] && boolean(root["requires_approval"]) &&
      root["requires_approval"].Scalar() == "true")
    {
      out_.requires_approval = true;
    }
  }

private:
  void error(const std::string & code, const std::string & path, const std::string & message)
  {
    out_.errors.push_back(SpecIssue{issueLayer(code), code, path, message});
  }
  void warning(const std::string & code, const std::string & path, const std::string & message)
  {
    out_.warnings.push_back(SpecIssue{issueLayer(code), code, path, message});
  }

  void top(const YAML::Node & root)
  {
    static const std::vector<std::string> kKeys = {
      "schema_version", "group_id", "incident", "rule", "priority", "expires_s", "requires_approval", "roles",
      "coupling", "fallback_template",
      // 展開器 plan_json 多的（registry/api.md 第 4 節以外，照收）
      "event_id", "event_type"};
    for (const auto & kv : root) {
      const std::string key = kv.first.as<std::string>();
      if (!contains(kKeys, key)) {
        warning("SCHEMA_UNKNOWN_KEY", key, "不認得的欄位 " + key + "（會被忽略）");
      }
    }
    const YAML::Node v = root["schema_version"];
    if (!v || !v.IsScalar() || (v.Scalar() != "1.0" && v.Scalar() != "1.1")) {
      error("SCHEMA", "schema_version", "要是 \"1.0\" 或 \"1.1\"");
    }
    const YAML::Node p = root["priority"];
    if (!p || !p.IsScalar() || p.Scalar().size() != 2 || p.Scalar()[0] != 'P' || p.Scalar()[1] < '0' ||
      p.Scalar()[1] > '3')
    {
      error("SCHEMA", "priority", "要是 P0～P3");
    }
    double x = 0.0;
    if (root["expires_s"] && (!number(root["expires_s"], &x) || x < 0.0)) {
      error("SCHEMA", "expires_s", "要是 ≥ 0 的秒數");
    }
    if (root["requires_approval"] && !boolean(root["requires_approval"])) {
      error("SCHEMA", "requires_approval", "要是 true／false");
    }
    for (const char * key : {"group_id", "rule", "fallback_template"}) {
      if (root[key] && !root[key].IsScalar()) {
        error("SCHEMA", key, "要是字串");
      }
    }
  }

  void role(const YAML::Node & r, std::size_t index, std::size_t count, const std::vector<std::string> & names)
  {
    const std::string at = "roles[" + std::to_string(index) + "]";
    if (!r.IsMap()) {
      error("SCHEMA", at, "每個角色要是物件");
      return;
    }
    static const std::vector<std::string> kKeys = {
      "role", "platform", "required_capabilities", "optional", "skip_satisfies", "task_type", "description",
      "observe_pose", "standoff_m", "steps",
      // 展開器 plan_json 的
      "spec", "position", "location_source", "precedence"};
    for (const auto & kv : r) {
      const std::string key = kv.first.as<std::string>();
      if (!contains(kKeys, key)) {
        warning("SCHEMA_UNKNOWN_KEY", at + "." + key, "不認得的欄位 " + key + "（會被忽略）");
      }
    }
    const std::string name = names[index];
    if (name.empty()) {
      error("SCHEMA", at + ".role", "要有角色名稱（非空字串）");
    } else if (std::count(names.begin(), names.end(), name) > 1) {
      error("SCHEMA", at + ".role", "角色名稱 " + name + " 重複");
    }
    const bool optional = r["optional"] && r["optional"].IsScalar() && r["optional"].Scalar() == "true";
    if (r["optional"] && !boolean(r["optional"])) {
      error("SCHEMA", at + ".optional", "要是 true／false");
    }

    // ---- 平台、能力（vocabulary）----
    std::string platform = "any";
    std::uint8_t platform_code = 0;
    if (!text(r["platform"])) {
      error("SCHEMA", at + ".platform", "要有 platform（any 或 platforms.yaml 的名稱）");
    } else {
      platform = r["platform"].Scalar();
      if (platform != "any") {
        const PlatformEntry * pe = reg_.platform(platform);
        if (pe == nullptr) {
          error("UNKNOWN_PLATFORM", at + ".platform", "不認得的平台 " + platform + "（platforms.yaml）");
        } else {
          platform_code = pe->code;
        }
      }
    }
    std::vector<std::string> caps;
    if (const YAML::Node c = r["required_capabilities"]) {
      if (!c.IsSequence()) {
        error("SCHEMA", at + ".required_capabilities", "要是能力名稱的清單");
      } else {
        for (std::size_t k = 0; k < c.size(); ++k) {
          const std::string path = at + ".required_capabilities[" + std::to_string(k) + "]";
          if (!text(c[k])) {
            error("SCHEMA", path, "要是字串");
            continue;
          }
          const std::string cap = c[k].Scalar();
          const auto it = std::find_if(reg_.tools.begin(), reg_.tools.end(),
              [&](const ToolEntry & t) {return t.name == cap;});
          if (it == reg_.tools.end() || it->deprecated) {
            error("UNKNOWN_CAPABILITY", path, "不認得的能力 " + cap + "（tools.yaml）");
          } else if (!contains(caps, cap)) {
            caps.push_back(cap);
          }
        }
      }
    }

    // ---- 角色的 steps：spec_validator（PLN-2 的層全開）----
    YAML::Node spec = r["spec"] && r["spec"].IsMap() ? r["spec"] : r;
    const YAML::Node steps = spec["steps"];
    std::vector<std::string> actions;
    double service_time = 0.0;
    std::optional<std::array<double, 2>> where;
    if (steps && steps.IsSequence()) {
      for (std::size_t k = 0; k < steps.size(); ++k) {
        const YAML::Node s = steps[k];
        if (!s.IsMap() || !text(s["action"])) {
          continue;
        }
        const std::string a = s["action"].Scalar();
        if (!contains(actions, a)) {
          actions.push_back(a);
        }
        double d = 0.0;
        const YAML::Node ps = s["params"];
        if (ps && ps.IsMap() && number(ps["duration_s"], &d)) {
          service_time += d;
        } else if (const ActionEntry * ae = reg_.action(a)) {
          if (const ActionParam * p = ae->param("duration_s"); p != nullptr && p->has_default) {
            try {
              service_time += std::stod(p->default_value);
            } catch (const std::exception &) {
            }
          }
        }
        if (!where) {
          where = placeOf(s["location"], site_);
        }
      }
    }
    if (const auto p = placeOf(r["observe_pose"], site_)) {
      where = p;
    } else if (const auto q = placeOf(r["position"], site_)) {
      where = q;
    }
    ValidateOptions vopt;
    // 平台實作還沒做（not_started）只警告：和閘道同一個政策（docs/execution_backend_plan.md），能不能做由各台出價決定
    vopt.platform_support_is_error = false;
    vopt.check_preconditions = true;
    vopt.check_zones = true;
    vopt.uav_must_land_at_end = options_.uav_must_land_at_end;
    const SpecValidation v = validateSpec(YAML::Dump(spec), reg_, site_, platform_code,
        static_cast<std::uint8_t>(index), static_cast<std::uint8_t>(count), vopt);
    const auto prefix = [&](SpecIssue i) {
        i.path = i.path.empty() ? at : at + "." + i.path;
        return i;
      };
    for (const SpecIssue & e : v.errors) {
      out_.errors.push_back(prefix(e));
    }
    for (const SpecIssue & w : v.warnings) {
      out_.warnings.push_back(prefix(w));
    }

    // ---- 風險（risk）----
    for (const std::string & a : v.high_risk_actions) {
      warning("HIGH_RISK", at, name + " 的 " + a + " 是高風險動作（要核准）");
      out_.requires_approval = true;
    }
    for (const std::string & a : v.unverified_actions) {
      warning("AUTONOMY_NOT_VERIFIED", at, name + " 的 " + a + " 實作還沒 field_verified（要核准）");
      out_.requires_approval = true;
    }

    // ---- 機隊可行性（fleet）、續航（endurance）----
    if (actions.empty()) {
      return;   // steps 有錯，前面已經報
    }
    const auto capable = capableMembers(reg_, fleet_, platform, caps, actions);
    if (capable.empty()) {
      const std::string msg = name + " 目前沒有平台（" + platform + "）、能力、能做的動作都符合的載具";
      if (optional) {
        warning("OPTIONAL_ROLE_NO_ROBOT", at, msg + "（optional，會略過）");
      } else {
        error("ROLE_NO_ROBOT", at, msg + "（改用 fallback_template）");
        out_.use_fallback = true;
      }
      return;
    }
    if (where) {
      const EnduranceResult e = enduranceCheck(reg_, capable, (*where)[0], (*where)[1], service_time);
      if (e.known && !e.ok) {
        const std::string msg = name + "：每台能做的載具從目前位置過去、做完（" +
          std::to_string(static_cast<int>(service_time)) + " s）再回起點，都超過剩餘續航";
        if (optional) {
          warning("ENDURANCE_EXCEEDED", at, msg + "（optional）");
        } else {
          error("ENDURANCE_EXCEEDED", at, msg);
        }
      }
    }
  }

  void coupling(const YAML::Node & c, const std::vector<std::string> & names)
  {
    if (!c) {
      return;
    }
    if (!c.IsMap()) {
      error("SCHEMA", "coupling", "要是物件");
      return;
    }
    for (const auto & kv : c) {
      const std::string key = kv.first.as<std::string>();
      if (key != "precedence" && key != "sync_window_s" && key != "all_or_nothing" && key != "distinct_agent_set") {
        warning("SCHEMA_UNKNOWN_KEY", "coupling." + key, "不認得的欄位 " + key + "（會被忽略）");
      }
    }
    double x = 0.0;
    if (c["sync_window_s"] && (!number(c["sync_window_s"], &x) || x < 0.0)) {
      error("SCHEMA", "coupling.sync_window_s", "要是 ≥ 0 的秒數");
    }
    const YAML::Node p = c["precedence"];
    if (!p) {
      return;
    }
    if (!p.IsSequence()) {
      error("BAD_COUPLING", "coupling.precedence", "要是 [[先, 後], …]（原文的一維 [先, 後] 也收）");
      return;
    }
    // 一維 [A, B] 當成一組
    std::vector<YAML::Node> pairs;
    if (p.size() > 0 && p[0].IsScalar()) {
      pairs.push_back(p);
    } else {
      for (std::size_t i = 0; i < p.size(); ++i) {
        pairs.push_back(p[i]);
      }
    }
    for (std::size_t i = 0; i < pairs.size(); ++i) {
      const std::string at = "coupling.precedence[" + std::to_string(i) + "]";
      const YAML::Node q = pairs[i];
      if (!q.IsSequence() || q.size() != 2 || !text(q[0]) || !text(q[1])) {
        error("BAD_COUPLING", at, "要是 [先的角色, 後的角色]");
        continue;
      }
      for (std::size_t k = 0; k < 2; ++k) {
        if (!contains(names, q[k].Scalar())) {
          error("BAD_COUPLING", at, "角色 " + q[k].Scalar() + " 不在 roles");
        }
      }
      if (q[0].Scalar() == q[1].Scalar()) {
        error("BAD_COUPLING", at, "不能等自己");
      }
    }
  }

  const Registry & reg_;
  const Site * site_;
  const std::vector<FleetMember> & fleet_;
  const GroupValidateOptions & options_;
  GroupValidation & out_;
};
}  // namespace

std::vector<FleetMember> fleetFromRegistry(const Registry & registry, const Site * site)
{
  std::vector<FleetMember> out;
  for (const RobotEntry & r : registry.robots) {
    FleetMember m;
    m.id = r.id;
    m.name = r.name;
    m.platform = r.platform;
    m.capabilities = r.capabilities;
    m.home = homeOf(r, site);
    out.push_back(std::move(m));
  }
  return out;
}

std::vector<const FleetMember *> capableMembers(const Registry & registry, const std::vector<FleetMember> & fleet,
  const std::string & platform, const std::vector<std::string> & capabilities,
  const std::vector<std::string> & actions)
{
  std::vector<const FleetMember *> out;
  for (const FleetMember & m : fleet) {
    if (platform != "any" && m.platform != platform) {
      continue;
    }
    if (!std::all_of(capabilities.begin(), capabilities.end(),
      [&m](const std::string & c) {return contains(m.capabilities, c);}))
    {
      continue;
    }
    const auto can = supportedActions(registry, m.platform, m.capabilities);
    if (!std::all_of(actions.begin(), actions.end(), [&can](const std::string & a) {return can.count(a) > 0;})) {
      continue;
    }
    out.push_back(&m);
  }
  return out;
}

EnduranceResult enduranceCheck(const Registry & registry, const std::vector<const FleetMember *> & members,
  double x, double y, double service_time_s)
{
  EnduranceResult r;
  bool any_ok = false;
  for (const FleetMember * m : members) {
    const PlatformEntry * pe = registry.platform(m->platform);
    const auto start = m->position ? m->position : m->home;
    if (pe == nullptr || pe->endurance_s <= 0.0 || pe->cruise_speed <= 0.0 || !start) {
      any_ok = true;   // 不知道續航或起點：不判
      continue;
    }
    r.known = true;
    const auto home = m->home ? m->home : start;
    const double path = std::hypot(x - (*start)[0], y - (*start)[1]) + std::hypot(x - (*home)[0], y - (*home)[1]);
    const double need = path / pe->cruise_speed + service_time_s;
    any_ok = any_ok || need <= pe->endurance_s * std::clamp(m->battery, 0.0, 1.0);
  }
  r.ok = any_ok || !r.known;
  return r;
}

GroupValidation validateTaskSpec(const std::string & task_spec, const Registry & registry, const Site * site,
  const std::vector<FleetMember> & fleet, const GroupValidateOptions & options)
{
  GroupValidation out;
  YAML::Node root;
  try {
    root = YAML::Load(task_spec);
  } catch (const YAML::Exception & e) {
    out.errors.push_back(SpecIssue{"format", "SCHEMA", "", std::string("不是合法的 JSON：") + e.what()});
  }
  if (out.errors.empty()) {
    GroupChecker(registry, site, fleet, options, out).run(root);
  }
  // 只回報要求的層（其他層照樣檢查過）
  const auto wanted = [&options](const std::string & layer) {
      return options.layers.empty() || options.layers.count(layer) > 0;
    };
  const auto keep = [&wanted](std::vector<SpecIssue> & list) {
      list.erase(std::remove_if(list.begin(), list.end(), [&](const SpecIssue & i) {return !wanted(i.layer);}),
        list.end());
    };
  keep(out.errors);
  keep(out.warnings);
  for (const std::string & layer : validationLayers()) {
    if (!wanted(layer)) {
      continue;
    }
    const bool bad = std::any_of(out.errors.begin(), out.errors.end(),
        [&layer](const SpecIssue & i) {return i.layer == layer;});
    out.layers.push_back(LayerResult{layer, !bad});
  }
  return out;
}

std::string GroupValidation::toJson() const
{
  std::string j = "{\"schema_version\":\"1.0\",\"ok\":" + std::string(ok() ? "true" : "false") +
    ",\"requires_approval\":" + (requires_approval ? "true" : "false") +
    ",\"use_fallback\":" + (use_fallback ? "true" : "false") + ",\"layers\":[";
  for (std::size_t i = 0; i < layers.size(); ++i) {
    j += (i ? "," : "") + std::string("{\"layer\":") + cbba_core::jsonString(layers[i].layer) + ",\"ok\":" +
      (layers[i].ok ? "true" : "false") + "}";
  }
  j += "],\"errors\":[";
  for (std::size_t i = 0; i < errors.size(); ++i) {
    j += (i ? "," : "") + issueJson(errors[i]);
  }
  j += "],\"warnings\":[";
  for (std::size_t i = 0; i < warnings.size(); ++i) {
    j += (i ? "," : "") + issueJson(warnings[i]);
  }
  return j + "]}";
}

std::string handleValidateRequest(const std::string & request, const Registry & registry, const Site * site,
  const GroupValidateOptions & defaults)
{
  GroupValidation bad;
  const auto reject = [&bad](const std::string & path, const std::string & message) {
      bad.errors.push_back(SpecIssue{"format", "BAD_REQUEST", path, message});
      bad.layers.push_back(LayerResult{"format", false});
      return bad.toJson();
    };
  YAML::Node req;
  try {
    req = YAML::Load(request);
  } catch (const YAML::Exception & e) {
    return reject("", std::string("請求不是合法的 JSON：") + e.what());
  }
  if (!req.IsMap()) {
    return reject("", "請求要是 JSON 物件");
  }
  YAML::Node spec = req["task_spec"];
  if (!spec) {
    if (!req["roles"]) {
      return reject("task_spec", "要有 task_spec");
    }
    spec = req;   // 直接給一份 TaskSpec
  }

  GroupValidateOptions options = defaults;
  if (const YAML::Node o = req["options"]) {
    if (const YAML::Node ls = o["layers"]) {
      if (!ls.IsSequence()) {
        return reject("options.layers", "要是層名稱的清單");
      }
      options.layers.clear();
      for (std::size_t i = 0; i < ls.size(); ++i) {
        if (!ls[i].IsScalar() || !contains(validationLayers(), ls[i].Scalar())) {
          return reject("options.layers[" + std::to_string(i) + "]", "不認得的層（" +
                   std::string("format、vocabulary、params、preconditions、zones、fleet、endurance、risk、scale）"));
        }
        options.layers.insert(ls[i].Scalar());
      }
    }
    if (o["uav_must_land_at_end"] && boolean(o["uav_must_land_at_end"])) {
      options.uav_must_land_at_end = o["uav_must_land_at_end"].Scalar() == "true";
    }
  }

  std::vector<FleetMember> fleet = fleetFromRegistry(registry, site);
  if (const YAML::Node fs = req["fleet_state"]) {
    if (!fs.IsSequence()) {
      return reject("fleet_state", "要是清單");
    }
    std::vector<FleetMember> given;
    for (std::size_t i = 0; i < fs.size(); ++i) {
      const std::string at = "fleet_state[" + std::to_string(i) + "]";
      const YAML::Node f = fs[i];
      double id = 0.0;
      if (!f.IsMap() || !number(f["id"], &id) || id < 1.0 || id > 254.0 || id != std::floor(id)) {
        return reject(at + ".id", "要有機號 id（1～254）");
      }
      FleetMember m;
      const auto known = std::find_if(fleet.begin(), fleet.end(),
          [&](const FleetMember & k) {return k.id == static_cast<cbba_core::AgentId>(id);});
      if (known != fleet.end()) {
        m = *known;
      } else {
        m.id = static_cast<cbba_core::AgentId>(id);
      }
      if (text(f["platform"])) {
        m.platform = f["platform"].Scalar();
      }
      if (m.platform.empty()) {
        return reject(at + ".platform", "機號 " + std::to_string(m.id) + " 不在 fleet.yaml，要給 platform");
      }
      if (const YAML::Node c = f["available_capabilities"]) {
        if (!c.IsSequence()) {
          return reject(at + ".available_capabilities", "要是能力名稱的清單");
        }
        m.capabilities.clear();
        for (std::size_t k = 0; k < c.size(); ++k) {
          if (c[k].IsScalar()) {
            m.capabilities.push_back(c[k].Scalar());
          }
        }
      }
      double b = 1.0;
      if (f["battery"]) {
        if (!number(f["battery"], &b) || b < 0.0 || b > 1.0) {
          return reject(at + ".battery", "要是 0～1");
        }
        m.battery = b;
      }
      m.airborne = f["airborne"] && boolean(f["airborne"]) && f["airborne"].Scalar() == "true";
      if (const auto p = placeOf(f["position"], nullptr)) {
        m.position = p;
      }
      given.push_back(std::move(m));
    }
    fleet = std::move(given);   // 有給就只看給的（不在清單裡的載具 = 現在不能用）
  }
  return validateTaskSpec(YAML::Dump(spec), registry, site, fleet, options).toJson();
}

}  // namespace swarm_cbba
