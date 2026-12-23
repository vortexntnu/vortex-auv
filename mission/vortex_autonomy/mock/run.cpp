#include "run.hpp"

#include <spdlog/fmt/fmt.h>
#include <algorithm>
#include <ament_index_cpp/get_package_prefix.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <atomic>
#include <fstream>
#include <stdexcept>
#include <thread>

#include "vortex_autonomy/mission.hpp"

namespace vortex::autonomy::mock {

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
        {"drift", &f.drift}};
    const auto it = numbers.find(key);
    if (it != numbers.end()) {
        *it->second = v.as<double>();
    } else if (key == "unseen") {
        f.unseen = v.as<std::vector<std::string>>();
    } else if (key == "no_map") {
        o.map = !v.as<bool>();
    } else if (key == "decoys") {
        decoys = v.as<bool>();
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
    for (const auto& [name, p] : world.fitted_map()) {
        text(p, "&#9651;", "gray");
    }
    for (const auto& tr : world.tracks()) {
        if (tr->confirmed) {
            dot(tr->pos.x(), tr->pos.y(), 2.5, "purple");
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
        return ament_index_cpp::get_package_share_directory("vortex_autonomy") +
               "/config/robosub.yaml";
    } catch (const ament_index_cpp::PackageNotFoundError&) {
        throw std::runtime_error(
            "vortex_autonomy not found, source the workspace first");
    }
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
    for (const auto& [key, value] : changes) {
        if (key.rfind("mock.", 0) != 0) {
            set(file, key, value);
        }
    }
    file["mission"]["role"] = Rng(seed + 99).choice(course.layout.roles);
    const Config cfg = parse_config(file);

    MockRobot robot(course, seed, cfg, faults, o.difficulty);
    robot.verbose = o.verbose;
    Mission mission(
        robot, cfg,
        o.map ? std::optional(drawn_map(course, seed, o.map_sigma, 5.0))
              : std::nullopt);
    robot.judge.doing = [&] { return mission.tree().running_path(); };
    const double limit = cfg.mission.time_limit_s;
    Status st = Status::running;
    Track2 way;
    for (int k = 0;
         robot.now() < limit && st == Status::running && !robot.judge.breached;
         ++k) {
        st = mission.step();
        robot.step();
        if (!o.plot.empty() && k % 5 == 0) {
            way.real.push_back(robot.true_pose().xy());
            way.odom.push_back(robot.pose().xy());
        }
    }

    const Judge& j = robot.judge;
    RunResult r;
    r.seed = seed;
    r.score = j.score(robot.now(), limit);
    r.share = static_cast<double>(j.score(limit, limit)) /
              std::max(1, j.max_points());
    r.time = robot.now();
    r.finished = st == Status::success;
    r.drift = robot.pose().dist_xy(robot.true_pose());
    r.points = j.points;
    r.collisions = j.collisions;
    r.tasks = mission.ctx().bb.results;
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
        plot(o.plot, course, mission.ctx().world, way,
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

}  // namespace vortex::autonomy::mock
