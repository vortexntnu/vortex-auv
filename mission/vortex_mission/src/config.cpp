#include "vortex_mission/config.hpp"

#include <spdlog/fmt/fmt.h>
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <numeric>
#include <set>

#include "vortex_mission/tasks.hpp"

namespace vortex::mission {

namespace {

/** A piece of the file that knows its name, for errors that say where. */
struct Entry {
    YAML::Node node;
    std::string name;

    bool has(const std::string& key) const {
        return node.IsMap() && node[key].IsDefined() && !node[key].IsNull();
    }
    Entry operator[](const std::string& key) const {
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

/** One point, or a list of them. */
std::vector<Vec3> points(const Entry& p) {
    std::vector<std::vector<double>> rows;
    if (p.node.IsSequence() && p.node.size() && p.node[0].IsScalar()) {
        rows.push_back(p.as<std::vector<double>>());
    } else {
        rows = p.as<std::vector<std::vector<double>>>();
    }
    std::vector<Vec3> out;
    for (const auto& r : rows) {
        if (r.size() != 3) {
            throw std::runtime_error(p.name + ": a point needs three numbers");
        }
        out.emplace_back(r[0], r[1], r[2]);
    }
    return out;
}

CameraConfig camera(const Entry& p) {
    return {rad(p.get<double>("hfov_deg")), rad(p.get<double>("vfov_deg")),
            p.vec3("offset")};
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

std::string fill_role(std::string s, const std::string& role) {
    const std::string mark = "{role}";
    for (size_t i; (i = s.find(mark)) != std::string::npos;) {
        s.replace(i, mark.size(), role);
    }
    return s;
}

Config read(const YAML::Node& file) {
    const Entry top{file, "mission file"};
    Config c;

    const Entry v{top["vehicle"].node, "vehicle"};
    auto& ve = c.vehicle;
    ve.speed = v.get<double>("speed");
    ve.turn_rate = rad(v.get<double>("turn_rate_deg"));
    ve.stuck_s = v.get<double>("stuck_s");
    ve.pos_tol = v.get<double>("pos_tol");
    ve.yaw_tol = v.get<double>("yaw_tol");
    ve.clearance = v.get<double>("clearance");
    ve.min_depth = v.get<double>("min_depth");
    ve.max_depth = v.get<double>("max_depth");
    ve.view_altitude = v.get<double>("view_altitude");
    ve.size = v.vec3("size");
    ve.front = camera(v["cameras"]["front"]);
    ve.down = camera(v["cameras"]["down"]);
    for (const auto& name : keys(v["tools"].node)) {
        const Entry t = v["tools"][name];
        ve.tools[name] = {t.vec3("offset"), t.vec3("line_up"),
                          t.get("radius", 0.0), t.get("sink", 0.0),
                          t.get("count", 2)};
    }

    const Entry w{top["world"].node, "world"};
    c.world = {w.get<int>("min_hits"),
               w.get<double>("tentative_s"),
               w.get<double>("wander_m2_per_s"),
               w.get<double>("measured_std_m"),
               w.get<double>("map_sigma_m"),
               w.get<double>("start_sigma_m"),
               rad(w.get<double>("turn_sigma_deg")),
               w.get<double>("stray")};

    const Entry m{top["moves"].node, "moves"};
    const auto motion = m.get<std::string>("motion");
    if (motion != "path" && motion != "waypoints") {
        throw std::runtime_error("moves: motion is path or waypoints, not " +
                                 motion);
    }
    c.moves = {motion == "path",
               m.get<double>("before_m"),
               m.get<double>("after_m"),
               m.get<double>("run_out_m"),
               m.get<double>("pass_tol_m"),
               m.get<double>("aim_std_m"),
               m.get<double>("aim_miss_m"),
               m.get<double>("aim_max_s")};

    for (const auto& name : keys(top["classes"].node)) {
        const Entry p{file["classes"][name], "class " + name};
        ClassConfig k;
        k.name = name;
        k.kind = p.get("kind", name);
        k.down_camera = p.get<std::string>("camera", "front") == "down";
        k.vote = p.get("vote", 1.0);
        k.solid = p.get("solid", 0.0);
        k.radius = p.get("radius", 0.0);
        k.type = p.get("type", -1);
        k.subtype = p.get("subtype", std::vector<int>{});
        c.classes.push_back(k);
    }
    for (const auto& name : keys(top["props"].node)) {
        const Entry p{file["props"][name], "prop " + name};
        PropConfig q;
        q.name = name;
        for (const auto& what : keys(p["parts"].node)) {
            for (const auto& at : points(p["parts"][what])) {
                q.parts.push_back({what, at});
            }
        }
        q.count = p.get("count", 1);
        q.mirror = p.get("mirror", false);
        q.one_sided = p.get("one_sided", false);
        q.needs = p.get("needs", Names{});
        for (const auto& s :
             p.get("solid", std::vector<std::vector<double>>{})) {
            q.solid.emplace_back(s.at(0), s.at(1));
        }
        q.solid_radius = p.get("solid_radius", 0.0);
        if (p.has("solid_top")) {
            q.solid_top = p.get<double>("solid_top");
        }
        q.view_m = p.get("view_m", q.view_m);
        q.sees_m = p.get("sees_m", q.sees_m);
        q.spread_m = p.get("spread_m", q.spread_m);
        for (const auto& k : c.classes) {
            q.down_camera |=
                k.down_camera &&
                std::any_of(q.parts.begin(), q.parts.end(), [&](const auto& a) {
                    return a.what == k.name || a.what == k.kind;
                });
        }
        c.props.push_back(q);
    }

    const Entry s{top["mission"].node, "mission"};
    c.role = s.get<std::string>("role");
    c.time_limit_s = s.get<double>("time_limit_s");
    c.start_depth = s.get<double>("start_depth");
    c.points_per_minute = s.get<double>("points_per_minute");
    c.random_pinger = s.get("random_pinger", false);
    c.time_pays_after = s.get("time_pays_after", std::vector<Names>{});
    for (const auto& name : keys(top["tasks"].node)) {
        const Entry p{file["tasks"][name], "task " + name};
        TaskConfig t;
        t.name = name;
        t.run = p.get<std::string>("run");
        t.prop = p.get<std::string>("prop");
        t.pinger = p.get<std::string>("pinger", "");
        t.points = p.get<double>("points");
        t.seconds = p.get<double>("seconds");
        t.chance = p.get("chance", 0.8);
        t.after = p.get("after", Names{});
        t.last = p.get("last", false);
        t.settings = p.node;
        t.role = c.role;
        c.tasks.push_back(t);
    }
    return c;
}

}  // namespace

Names TaskConfig::names(const std::string& key) const {
    Names out;
    if (const auto n = settings[key]) {
        out = n.IsScalar() ? Names{n.as<std::string>()} : n.as<Names>();
    }
    for (auto& s : out) {
        s = fill_role(s, role);
    }
    return out;
}

const ClassConfig* Config::find_class(const std::string& name) const {
    for (const auto& c : classes) {
        if (c.name == name) {
            return &c;
        }
    }
    return nullptr;
}

const PropConfig* Config::find_prop(const std::string& name) const {
    for (const auto& p : props) {
        if (p.name == name) {
            return &p;
        }
    }
    return nullptr;
}

CheckResult check(const YAML::Node& file) {
    CheckResult out;
    Config c;
    try {
        c = read(file);
    } catch (const std::exception& e) {
        out.errors.push_back(e.what());
        return out;
    }
    const Known known{out.errors};
    Names classes, kinds, props, tasks, runs;
    std::set<std::string> in_props;
    for (const auto& k : c.classes) {
        classes.push_back(k.name);
        kinds.push_back(k.name);
        kinds.push_back(k.kind);
        if (k.type < 0 || k.subtype.empty()) {
            out.warnings.push_back("class " + k.name +
                                   ": no type and subtype, the real detector "
                                   "will never report it");
        }
    }
    for (const auto& p : c.props) {
        props.push_back(p.name);
        for (const auto& k : keys(file["props"][p.name])) {
            known("prop " + p.name, k,
                  {"parts", "count", "mirror", "needs", "solid", "solid_radius",
                   "solid_top", "view_m", "sees_m", "spread_m", "one_sided"},
                  "setting");
        }
        for (const auto& a : p.parts) {
            known("prop " + p.name, a.what, kinds, "class or kind");
        }
        for (const auto& n : p.needs) {
            known("prop " + p.name + " needs", n, classes, "class");
        }
    }
    for (const auto& t : c.tasks) {
        tasks.push_back(t.name);
    }
    for (const auto& [name, kind] : task_kinds()) {
        runs.push_back(name);
    }
    for (const auto& group : c.time_pays_after) {
        for (const auto& t : group) {
            known("mission time_pays_after", t, tasks, "task");
        }
    }
    for (const auto& t : c.tasks) {
        const std::string where = "task " + t.name;
        known(where, t.prop, props, "prop");
        known(where, t.run, runs, "task function");
        for (const auto& a : t.after) {
            known(where + " after", a, tasks, "task");
        }
        const auto kind = task_kinds().find(t.run);
        if (kind == task_kinds().end()) {
            continue;
        }
        Names all{"run",    "prop",  "points", "seconds",
                  "chance", "after", "last",   "pinger"};
        for (const auto& n : kind->second.needs) {
            all.push_back(n);
            if (!t.settings[n]) {
                out.errors.push_back(where + ": " + n + " is missing");
            }
        }
        all.insert(all.end(), kind->second.may.begin(), kind->second.may.end());
        for (const auto& k : keys(t.settings)) {
            known(where, k, all, "setting");
        }
        if (const auto tool = t.settings["tool"]) {
            Names tools;
            for (const auto& [name, _] : c.vehicle.tools) {
                tools.push_back(name);
            }
            known(where, tool.as<std::string>(), tools, "tool");
        }
        for (const auto& k : {"through", "into", "openings", "face"}) {
            for (const auto& n : t.names(k)) {
                known(where + " " + k, n, classes, "class");
            }
        }
    }
    return out;
}

Config parse_config(const YAML::Node& file) {
    const auto errors = check(file).errors;
    if (!errors.empty()) {
        std::string all;
        for (const auto& e : errors) {
            all += (all.empty() ? "" : "\n") + e;
        }
        throw std::runtime_error(all);
    }
    return read(file);
}

void keep_tasks(Config& cfg, const Names& names) {
    for (const auto& name : names) {
        if (std::none_of(cfg.tasks.begin(), cfg.tasks.end(),
                         [&](const auto& t) { return t.name == name; })) {
            throw std::runtime_error("no task named " + name);
        }
    }
    const auto left_out = [&](const std::string& name) {
        return std::count(names.begin(), names.end(), name) == 0;
    };
    // not erase_if: assigning a yaml node changes the one it shares
    std::vector<TaskConfig> kept;
    std::copy_if(cfg.tasks.begin(), cfg.tasks.end(), std::back_inserter(kept),
                 [&](const auto& t) { return !left_out(t.name); });
    cfg.tasks = std::move(kept);
    for (auto& group : cfg.time_pays_after) {
        std::erase_if(group, left_out);
    }
    std::erase_if(cfg.time_pays_after,
                  [](const auto& group) { return group.empty(); });
}

CourseMap load_premap(const std::string& path, const Config& cfg) {
    CourseMap out;
    Names props, errors;
    for (const auto& p : cfg.props) {
        props.push_back(p.name);
    }
    const Entry top{YAML::LoadFile(path), path};
    for (const auto& name : keys(top["objects"].node)) {
        const Entry o = top["objects"][name];
        const Vec3 p = o.vec3("position");
        double yaw = rad(o.get("yaw_deg", 0.0));  // easier by hand
        if (o.has("orientation")) {
            const auto q = o.get<std::vector<double>>("orientation");
            yaw = 2 * std::atan2(q.at(2), q.at(3));
        }
        out.props.emplace_back(name == "bin" ? "bins" : name, pose_at(p, yaw));
        Known{errors}(path, out.props.back().first, props, "prop");
    }
    if (!errors.empty()) {
        throw std::runtime_error(errors[0]);
    }
    return out;
}

void save_premap(const std::string& path, const CourseMap& map) {
    std::string s =
        "# x towards the course from the start, y right, z depth\n"
        "reference_frame: start\nobjects:\n";
    for (const auto& [name, p] : map.props) {
        s += fmt::format(
            "  {}:\n    position: [{:.2f}, {:.2f}, {:.2f}]\n"
            "    orientation: [0, 0, {:.7f}, {:.7f}]\n",
            name == "bins" ? "bin" : name, p.x, p.y, p.z, std::sin(p.yaw / 2),
            std::cos(p.yaw / 2));
    }
    std::ofstream f(path + ".new");
    f << s;
    f.close();
    if (!f) {
        throw std::runtime_error("cannot write " + path);
    }
    if (std::filesystem::exists(path)) {
        std::filesystem::rename(path, path + ".old");
    }
    std::filesystem::rename(path + ".new", path);
}

CourseMap CourseMap::from_start(const Pose& start) const {
    CourseMap out = *this;
    for (auto& [_, p] : out.props) {
        p = start.compose(p).with_z(p.z);
    }
    return out;
}

CourseMap CourseMap::to_start(const Pose& start) const {
    CourseMap out = *this;
    for (auto& [_, p] : out.props) {
        p = start.to_local(p).with_z(p.z);
    }
    return out;
}

}  // namespace vortex::mission
