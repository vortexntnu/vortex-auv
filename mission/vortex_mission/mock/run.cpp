#include "run.hpp"

#include <spdlog/fmt/fmt.h>
#include <algorithm>
#include <ament_index_cpp/get_package_prefix.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <atomic>
#include <fstream>
#include <stdexcept>
#include <thread>

#include "vortex_mission/mission.hpp"

namespace vortex::mission::mock {

namespace {

/** Settings of the mock itself, taken out of the options. */
void apply(const std::string& key,
           const std::string& value,
           RunOptions& o,
           Faults& f,
           bool& decoys) {
    const YAML::Node v = YAML::Load(value);
    const std::map<std::string, double*> numbers{
        {"map_sigma", &o.map_sigma},
        {"moved_m", &o.moved_m},
        {"map_turn_deg", &o.map_turn_deg},
        {"omega", &f.omega},
        {"lag_s", &f.lag_s},
        {"miss", &f.miss},
        {"tool_fail", &f.tool_fail},
        {"blackout_s", &f.blackout_s},
        {"track_std_m", &f.track_std_m},
        {"track_std_deg", &f.track_std_deg},
        {"steady_m", &f.steady_m},
        {"sway_m", &f.sway_m},
        {"sway_s", &f.sway_s},
        {"drift_m_per_sqrt_s", &f.drift_m_per_sqrt_s},
        {"drift", &f.drift},
        {"nose_deg", &f.nose_deg},
        {"flat_deg", &f.flat_deg}};
    const auto it = numbers.find(key);
    if (it != numbers.end()) {
        *it->second = v.as<double>();
    } else if (key == "unseen") {
        f.unseen = v.as<std::vector<std::string>>();
    } else if (key == "one_sided") {
        f.one_sided = v.as<bool>();
    } else if (key == "solid") {
        f.solid = v.as<bool>();
    } else if (key == "lap") {
        o.lap = v.as<bool>();
    } else if (key == "moved") {
        o.moved = value;
    } else if (key == "no_map") {
        o.map = !v.as<bool>();
    } else if (key == "decoys") {
        decoys = v.as<bool>();
    } else if (key == "random_pinger") {
        f.random_pinger = v.as<bool>();
    } else if (key == "tree") {
        o.tree = value;
    } else if (key == "profile") {
        o.profile = value;
    } else {
        throw std::runtime_error("no mock setting named " + key);
    }
}

/** world.map_sigma_m=2 -> cfg["world"]["map_sigma_m"] = 2 */
void set(YAML::Node cfg, const std::string& key, const std::string& value) {
    const size_t dot = key.find('.');
    if (dot == std::string::npos) {
        cfg[key] = YAML::Load(value);
        return;
    }
    const YAML::Node part = cfg[key.substr(0, dot)];
    if (!part.IsMap()) {
        throw std::runtime_error("--set: no " + key.substr(0, dot) +
                                 " in the mission file");
    }
    set(part, key.substr(dot + 1), value);
}

struct Track2 {
    std::vector<Vec2> real, odom;
};

/** The run seen from above, north up. */
void plot(const std::string& file,
          const Course& c,
          const World& world,
          const Track2& way,
          const std::string& title) {
    const double k = 40;  // pixels per metre
    const double w = (c.y_max - c.y_min) * k, h = (c.x_max - c.x_min) * k;
    const auto X = [&](double y) { return (y - c.y_min) * k; };
    const auto Y = [&](double x) { return (c.x_max - x) * k; };
    std::ofstream f(file);
    f << fmt::format(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 -30 {:.0f} "
        "{:.0f}\" font-family=\"sans-serif\" font-size=\"16\">\n"
        "<rect y=\"-30\" width=\"100%\" height=\"100%\" fill=\"white\"/>\n"
        "<rect width=\"{:.0f}\" height=\"{:.0f}\" fill=\"none\" "
        "stroke=\"black\"/>\n<text x=\"5\" y=\"-10\">{}. Blue: the vehicle, "
        "dotted: its odometry, purple: what it believes, grey triangles: its "
        "map</text>\n",
        w, h + 30, w, h, title);
    const auto line = [&](const std::vector<Vec2>& ps, const char* style) {
        f << "<polyline fill=\"none\" " << style << " points=\"";
        for (const auto& p : ps) {
            f << fmt::format("{:.0f},{:.0f} ", X(p.y()), Y(p.x()));
        }
        f << "\"/>\n";
    };
    const auto dot = [&](double x, double y, double r, const char* colour) {
        f << fmt::format(
            "<circle cx=\"{:.0f}\" cy=\"{:.0f}\" r=\"{}\" fill=\"{}\"/>\n",
            X(y), Y(x), r, colour);
    };
    const auto text = [&](const Pose& p, const std::string& s,
                          const char* colour) {
        f << fmt::format(
            "<text x=\"{:.0f}\" y=\"{:.0f}\" fill=\"{}\">{}"
            "</text>\n",
            X(p.y), Y(p.x), colour, s);
    };
    for (const auto& e : c.layout.elements) {
        for (const auto& p : e->posts) {
            const bool mid = p.name.find(" mid ") != std::string::npos;
            dot(p.x, p.y, 4, mid ? "red" : "dimgray");
        }
        for (const auto& o : e->objs) {
            if (o->cam == Camera::down) {
                dot(o->pose.x, o->pose.y, 6, "orange");
            }
        }
        text(e->centre, e->name, "black");
    }
    for (const auto& o : c.decoys) {
        dot(o->pose.x, o->pose.y, 3, "silver");
    }
    for (const auto& e : c.layout.elements) {
        text(world.guess(e->name), "&#9651;", "gray");
    }
    for (const auto& tr : world.tracks()) {
        if (tr.confirmed) {
            dot(tr.pos.x(), tr.pos.y(), 2.5, "purple");
        }
    }
    line(way.odom, "stroke=\"teal\" stroke-dasharray=\"2 4\"");
    line(way.real, "stroke=\"blue\" stroke-width=\"1.5\"");
    f << "</svg>\n";
    if (!f) {
        throw std::runtime_error("cannot write " + file);
    }
}

}  // namespace

std::string default_config() {
    try {
        if (const char* f = std::getenv("MISSION_CONFIG")) {
            return f;
        }
        return ament_index_cpp::get_package_share_directory("vortex_mission") +
               "/config/robosub.yaml";
    } catch (const ament_index_cpp::PackageNotFoundError&) {
        throw std::runtime_error(
            "vortex_mission not found, source the workspace first");
    }
}

/** Someone drives past every prop, looks at it from two sides, and the map is
 * what was seen. The run itself then starts a little off that spot. */
CourseMap lap_map(Course course,  // its own, what is scored stays there
                  uint32_t seed,
                  const Config& given,
                  const Faults& faults,
                  double difficulty) {
    Config cfg = given;
    cfg.time_limit_s = 1e9;
    MockRobot robot(course, seed + 31337, cfg, faults, difficulty);
    Pilot pilot(robot, cfg);
    try {
        pilot.depth(cfg.start_depth);
        for (const auto& e : course.layout.elements) {
            const auto* p = cfg.find_prop(e->name);
            const Vec2 in = heading(pilot.here().bearing_to(e->centre));
            for (const double side : {-1.0, 1.0}) {
                const double off = p->down_camera ? 0.4 : e->radius + 2.0;
                const Vec2 at = e->centre.xy() + side * off * in;
                Pose to{at.x(), at.y(), cfg.start_depth, 0};
                to.yaw = to.bearing_to(e->centre);
                try {
                    pilot.go(to, {.tol = 0.5, .yaw_tol = 0.3});
                } catch (const Failed&) {
                    // look from here then
                }
                pilot.wait(5.0);
            }
        }
    } catch (const RunOver&) {
        // the map so far
    }
    Rng rng(seed + 7777);
    const Pose& s = course.start;
    const Pose again{s.x + rng.gauss(0, 0.3), s.y + rng.gauss(0, 0.3), 0,
                     s.yaw + rng.gauss(0, rad(4))};
    return pilot.world().learned().to_start(s).from_start(again);
}

RunResult run(uint32_t seed, const RunOptions& given) {
    RunOptions o = given;
    Faults faults;
    bool decoys = true;
    std::vector<std::pair<std::string, std::string>> changes;
    for (const auto& kv : o.sets) {
        const size_t eq = kv.find('=');
        if (eq == std::string::npos) {
            throw std::runtime_error("--set " + kv + ": use name=value");
        }
        changes.emplace_back(kv.substr(0, eq), kv.substr(eq + 1));
    }
    for (const auto& [key, value] : changes) {
        if (key.rfind("mock.", 0) == 0) {
            apply(key.substr(5), value, o, faults, decoys);
        }
    }
    Course course(o.profile, seed, decoys);
    YAML::Node file =
        YAML::LoadFile(o.config.empty() ? default_config() : o.config);
    if (o.config.empty() && o.profile != "robosub") {
        file = mission_file(course.layout, file);
    }
    file["mission"]["random_pinger"] = faults.random_pinger;
    for (const auto& [key, value] : changes) {
        if (key.rfind("mock.", 0) != 0) {
            set(file, key, value);
        }
    }
    file["mission"]["role"] = Rng(seed + 99).choice(course.layout.roles);
    Config cfg = parse_config(file);
    if (!o.tasks.empty()) {
        keep_tasks(cfg, o.tasks);
    }

    CourseMap map = o.lap
                        ? lap_map(Course(o.profile, seed, decoys), seed, cfg,
                                  faults, o.difficulty)
                        : drawn_map(course, seed, o.map_sigma, o.map_turn_deg);
    std::map<std::string, double> map_off;
    for (const auto& e : course.layout.elements) {
        for (const auto& [name, p] : map.props) {
            if (name == e->name) {
                map_off[name] = p.dist_xy(e->centre);
            }
        }
    }
    move_props(map, seed, o.moved_m, o.moved);
    MockRobot robot(course, seed, cfg, faults, o.difficulty);
    robot.verbose = o.verbose;
    Pilot pilot(robot, cfg, o.map ? std::optional(map) : std::nullopt);
    robot.judge.doing = [&] { return pilot.doing(); };
    const double limit = cfg.time_limit_s;
    Track2 way;
    if (!o.plot.empty()) {
        robot.on_step = [&] {
            way.real.push_back(robot.true_pose().xy());
            way.odom.push_back(robot.pose().xy());
        };
    }
    const Report report =
        o.tree.empty() ? run_mission(pilot) : run_tree(pilot, o.tree);

    const Judge& j = robot.judge;
    RunResult r;
    r.seed = seed;
    r.score = j.score(robot.now(), limit);
    r.share = static_cast<double>(j.score(limit, limit)) /
              std::max(1, j.max_points());
    r.time = robot.now();
    r.finished = report.finished;
    r.drift = robot.pose().dist_xy(robot.true_pose());
    r.points = j.points;
    r.collisions = j.collisions;
    r.tasks = report.tasks;
    r.map_off = map_off;
    for (const auto& e : course.layout.elements) {
        int& lost = r.lost[e->kind];
        lost += e->max_points();
        for (const auto& p : j.points) {
            if (p.what.rfind(e->name + ":", 0) == 0) {
                lost -= p.points;
            }
        }
    }
    if (!o.plot.empty()) {
        plot(o.plot, course, pilot.world(), way,
             fmt::format("{} seed {}, {} points, {:.0f} s", o.profile, seed,
                         r.score, r.time));
    }
    return r;
}

std::vector<RunResult> run_all(const std::vector<uint32_t>& seeds,
                               const RunOptions& options,
                               int jobs) {
    std::vector<RunResult> out(seeds.size());
    std::atomic<size_t> next{0};
    std::vector<std::thread> threads;
    for (int k = 0; k < std::max(1, jobs); ++k) {
        threads.emplace_back([&] {
            for (size_t i; (i = next++) < seeds.size();) {
                try {
                    out[i] = run(seeds[i], options);
                } catch (const std::exception& e) {
                    out[i].seed = seeds[i];
                    out[i].crash = e.what();
                }
            }
        });
    }
    for (auto& t : threads) {
        t.join();
    }
    return out;
}

}  // namespace vortex::mission::mock
