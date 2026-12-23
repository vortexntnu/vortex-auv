#include <algorithm>
#include <map>
#include <numeric>
#include <set>
#include <stdexcept>

#include "vortex_autonomy/config.hpp"
#include "vortex_autonomy/tasks.hpp"

namespace vortex::autonomy {

namespace {

using Names = std::vector<std::string>;

/** A part of the file that knows its name, for errors that say where. */
struct Part {
    YAML::Node node;
    std::string name;

    bool has(const std::string& key) const {
        return node.IsMap() && node[key].IsDefined() && !node[key].IsNull();
    }
    Part operator[](const std::string& key) const {
        if (!has(key)) {
            throw std::runtime_error(name + ": " + key + " is missing");
        }
        return {node[key], name + " " + key};
    }
    template <typename T>
    T as() const {
        try {
            return node.as<T>();
        } catch (const YAML::Exception&) {
            throw std::runtime_error(name + ": cannot read '" +
                                     YAML::Dump(node) + "'");
        }
    }
    template <typename T>
    T get(const std::string& key) const {
        return (*this)[key].as<T>();
    }
    template <typename T>
    T get(const std::string& key, const T& fallback) const {
        return has(key) ? get<T>(key) : fallback;
    }
    Vec3 vec3(const std::string& key) const {
        if (!has(key)) {
            return Vec3::Zero();
        }
        const auto v = get<std::vector<double>>(key);
        if (v.size() != 3) {
            throw std::runtime_error(name + ": " + key +
                                     " needs three numbers");
        }
        return {v[0], v[1], v[2]};
    }
};

CameraConfig camera(const Part& p) {
    return {rad(p.get<double>("hfov_deg")), rad(p.get<double>("vfov_deg")),
            p.vec3("offset")};
}

ClassConfig class_config(const std::string& name, const Part& p) {
    ClassConfig c;
    c.name = name;
    c.group = p.get("group", name);
    c.down_camera = p.get<std::string>("camera", "front") == "down";
    c.max_count = p.get("max_count", c.max_count);
    c.view_distance = p.get("view_distance", c.view_distance);
    c.min_separation = p.get("min_separation", c.min_separation);
    c.vote = p.get("vote", c.vote);
    c.radius = p.get("radius", c.radius);
    c.obstacle_radius = p.get("obstacle_radius", c.obstacle_radius);
    for (const auto& q :
         p.get("obstacle_points", std::vector<std::vector<double>>{})) {
        c.obstacle_points.emplace_back(q.at(0), q.at(1));
    }
    c.type = p.get("type", c.type);
    c.subtype = p.get("subtype", c.subtype);
    return c;
}

size_t edits(const std::string& a, const std::string& b) {
    std::vector<size_t> row(b.size() + 1);
    std::iota(row.begin(), row.end(), 0);
    for (size_t i = 1; i <= a.size(); ++i) {
        size_t diagonal = row[0];
        row[0] = i;
        for (size_t j = 1; j <= b.size(); ++j) {
            const size_t cost = diagonal + (a[i - 1] != b[j - 1]);
            diagonal = row[j];
            row[j] = std::min({row[j] + 1, row[j - 1] + 1, cost});
        }
    }
    return row.back();
}

/** Reports a name that is not among the known ones, with the nearest. */
struct Known {
    Names& errors;

    void operator()(const std::string& where,
                    const std::string& name,
                    const Names& among,
                    const std::string& what) const {
        if (std::count(among.begin(), among.end(), name)) {
            return;
        }
        std::string line = where + ": no " + what + " named '" + name + "'";
        const auto near = std::min_element(
            among.begin(), among.end(), [&](const auto& a, const auto& b) {
                return edits(name, a) < edits(name, b);
            });
        if (near != among.end() &&
            edits(name, *near) <= std::max<size_t>(1, name.size() / 2)) {
            line += ", did you mean '" + *near + "'?";
        } else {
            line += " (there are:";
            for (const auto& a : among) {
                line += " " + a;
            }
            line += ")";
        }
        errors.push_back(line);
    }
};

Names keys(const YAML::Node& map) {
    Names out;
    for (const auto& kv : map) {
        out.push_back(kv.first.as<std::string>());
    }
    return out;
}

Names one_or_more(const YAML::Node& n) {
    return n.IsScalar() ? Names{n.as<std::string>()} : n.as<Names>();
}

std::string fill_role(std::string s, const std::string& role) {
    for (size_t i; (i = s.find("{role}")) != std::string::npos;) {
        s.replace(i, 6, role);
    }
    return s;
}

const Names kTaskKeys{"name",     "template", "area", "budget_s",
                      "attempts", "min_s",    "final"};
const Names kClassKeys{"prefer",   "classes", "centre",   "side", "targets",
                       "fallback", "board",   "openings", "face"};

}  // namespace

CheckResult check(const YAML::Node& file) {
    CheckResult out;
    auto& errors = out.errors;
    const Known known{errors};
    const Part top{file, "mission file"};
    const auto classes = top["classes"].node, areas = top["areas"].node;
    const Names class_names = keys(classes), area_names = keys(areas);
    const Names tools = keys(top["vehicle"]["tools"].node);
    const auto role = top["mission"].get<std::string>("role");

    Names template_names;
    for (const auto& [name, t] : templates()) {
        template_names.push_back(name);
    }
    std::set<std::string> seen_names;
    int i = 0;
    for (const auto& task : top["mission"]["tasks"].node) {
        const Part t{task, "task " + std::to_string(++i)};
        const std::string where = "task " + t.get("name", std::to_string(i));
        for (const std::string k : {"name", "template", "budget_s"}) {
            if (!t.has(k)) {
                errors.push_back(where + ": " + k + " is missing");
            }
        }
        if (t.has("name") &&
            !seen_names.insert(t.get<std::string>("name")).second) {
            errors.push_back(where + ": two tasks have this name");
        }
        if (!t.has("template")) {
            continue;
        }
        const auto kind = t.get<std::string>("template");
        known(where, kind, template_names, "template");
        const auto found = templates().find(kind);
        if (found == templates().end()) {
            continue;
        }
        Names settings = found->second.needs;
        for (const auto& k : settings) {
            if (!t.has(k)) {
                errors.push_back(where + ": " + k + " is missing");
            }
        }
        settings.insert(settings.end(), found->second.may.begin(),
                        found->second.may.end());
        settings.insert(settings.end(), kTaskKeys.begin(), kTaskKeys.end());
        for (const auto& k : keys(task)) {
            known(where, k, settings, "setting");
        }
        for (const auto& k : kClassKeys) {
            if (t.has(k)) {
                for (const auto& c : one_or_more(task[k])) {
                    known(where + ", " + k, fill_role(c, role), class_names,
                          "class");
                }
            }
        }
        if (t.has("area")) {
            known(where, t.get<std::string>("area"), area_names, "area");
        }
        if (t.has("tool")) {
            known(where, t.get<std::string>("tool"), tools, "tool");
        }
    }
    for (const auto& a : area_names) {
        for (const auto& c : one_or_more(areas[a]["classes"])) {
            known("area " + a, c, class_names, "class");
        }
    }
    std::map<std::pair<int, int>, std::string> seen;
    for (const auto& name : class_names) {
        const auto c = classes[name];
        if (!c["type"] || !c["subtype"]) {
            out.warnings.push_back("class " + name +
                                   ": no type/subtype, so only the mock can "
                                   "see it");
            continue;
        }
        for (const int s : c["subtype"].as<std::vector<int>>()) {
            const auto [it, fresh] =
                seen.emplace(std::pair{c["type"].as<int>(), s}, name);
            if (!fresh) {
                errors.push_back("class " + name +
                                 ": same type and subtype as " + it->second);
            }
        }
    }
    return out;
}

Config parse_config(const YAML::Node& file) {
    const auto errors = check(file).errors;
    if (!errors.empty()) {
        std::string all = "mission file:";
        for (const auto& e : errors) {
            all += "\n  " + e;
        }
        throw std::runtime_error(all);
    }
    const Part top{file, "mission file"};
    const Part v = top["vehicle"], w = top["world"], s = top["search"],
               m = top["moves"], mission = top["mission"];
    Config c;
    c.vehicle = {
        .speed = v.get<double>("speed"),
        .stuck_s = v.get<double>("stuck_s"),
        .pos_tol = v.get<double>("pos_tol"),
        .yaw_tol = v.get<double>("yaw_tol"),
        .clearance = v.get<double>("clearance"),
        .min_depth = v.get<double>("min_depth"),
        .max_depth = v.get<double>("max_depth"),
        .size = (v["size"], v.vec3("size")),
        .front = camera(v["cameras"]["front"]),
        .down = camera(v["cameras"]["down"]),
        .view_altitude = v["cameras"]["down"].get<double>("view_altitude"),
        .tools = {}};
    for (const auto& name : keys(v["tools"].node)) {
        const Part t = v["tools"][name];
        t["offset"];
        c.vehicle.tools[name] = {t.vec3("offset"), t.vec3("line_up"),
                                 t.get("radius", 0.0), t.get("sink", 0.0)};
    }
    c.world = {.min_hits = w.get("min_hits", 3),
               .tentative_timeout_s = w.get("tentative_timeout_s", 3.0),
               .process_noise = w.get("process_noise_m2_per_s", 0.0004),
               .measure_std_m = w.get<double>("measure_std_m"),
               .map_sigma = w.get("map_sigma_m", 1.0),
               .map_start_sigma = w.get("map_start_sigma_m", 0.5),
               .map_rot_sigma = rad(w.get("map_rot_sigma_deg", 5.0)),
               .map_gate = w.get("map_gate", false)};
    using Numbers = std::vector<double>;
    c.search = {.no_map_ahead_m = s.get<double>("no_map_ahead_m"),
                .front_extra_m = s.get<double>("front_extra_m"),
                .down_spacing_m = s.get<double>("down_spacing_m"),
                .sweep_deg = s.get<Numbers>("sweep_deg"),
                .circle_deg = s.get<Numbers>("circle_deg"),
                .down_points = s.get<int>("down_points")};
    c.moves = {
        .smooth_path = m.get<std::string>("motion", "waypoints") == "path",
        .line_up_m = m.get<double>("line_up_m"),
        .pass_after_m = m.get<double>("pass_after_m"),
        .run_out_m = m.get("run_out_m", 0.0),
        .pass_tol_m = m.get("pass_tol_m", 0.35),
        .aim_look_s = m.get<double>("aim_look_s"),
        .aim_miss_m = m.get<double>("aim_miss_m"),
        .aim_max_s = m.get<double>("aim_max_s"),
        .back_out_m = m.get("back_out_m", 0.8),
        .back_out_s = m.get("back_out_s", 10.0)};
    for (const auto& name : keys(top["classes"].node)) {
        c.classes.push_back(class_config(name, top["classes"][name]));
    }
    for (const auto& name : keys(top["areas"].node)) {
        const Part a = top["areas"][name];
        c.areas.push_back({name, a.get<Names>("classes"), a.get("count", 1),
                           a.get("radius", 2.0)});
    }
    c.mission = {.role = mission.get<std::string>("role"),
                 .default_divider_side =
                     mission.get<std::string>("default_divider_side", "right"),
                 .time_limit_s = mission.get<double>("time_limit_s"),
                 .reserve_s = mission.get<double>("reserve_s"),
                 .start_depth = mission.get<double>("start_depth"),
                 .tasks = {}};
    for (const auto& task : mission["tasks"].node) {
        const Part t{task, "task " + task["name"].as<std::string>()};
        c.mission.tasks.push_back(
            {.name = t.get<std::string>("name"),
             .template_name = t.get<std::string>("template"),
             .area = t.get<std::string>("area", ""),
             .budget_s = t.get<double>("budget_s"),
             .min_s = t.get("min_s", 20.0),
             .attempts = t.get("attempts", 1),
             .final = t.get("final", false),
             .settings = task});
    }
    return c;
}

const ClassConfig* Config::find_class(const std::string& name) const {
    for (const auto& c : classes) {
        if (c.name == name) {
            return &c;
        }
    }
    return nullptr;
}

const AreaConfig* Config::find_area(const std::string& name) const {
    for (const auto& a : areas) {
        if (a.name == name) {
            return &a;
        }
    }
    return nullptr;
}

CourseMap load_premap(const std::string& path) {
    CourseMap out;
    const Part top{YAML::LoadFile(path), path};
    for (const auto& name : keys(top["objects"].node)) {
        const Part o = top["objects"][name];
        const Vec3 p = o.vec3("position");
        const auto q = o.get<std::vector<double>>("orientation");
        out.areas.emplace_back(name == "bin" ? "bins" : name,
                               pose_at(p, 2 * std::atan2(q.at(2), q.at(3))));
    }
    return out;
}

}  // namespace vortex::autonomy
