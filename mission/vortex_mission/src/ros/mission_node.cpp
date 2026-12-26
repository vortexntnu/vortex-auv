#include <spdlog/fmt/fmt.h>
#include <spdlog/spdlog.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <iterator>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <thread>
#include <utility>

#include "ros_robot.hpp"

/** Runs a mission file on the vehicle:
 *   mission --config robosub.yaml [--map premap.yaml]
 *           [--tree director.xml] [--tasks gate slalom]
 *           [--course ahead|left|right|behind] [--save new_premap.yaml]
 * or only looks on while someone drives, and writes a premap of what it sees:
 *   mission --config robosub.yaml --watch --save premap.yaml */
namespace {

using namespace vortex::mission;  // NOLINT(build/namespaces)
using std::chrono::milliseconds;

std::atomic<bool> stop{false};

/** Where the course is as seen from the vehicle at the start [deg]. */
const std::map<std::string, double> kCourse{{"ahead", 0},
                                            {"right", 90},
                                            {"behind", 180},
                                            {"left", -90}};

struct Args {
    std::string config, map, tree, save, course{"ahead"};
    bool watch{false};
    std::vector<std::string> tasks;
};

Args parse(const std::vector<std::string>& argv) {
    Args a;
    for (size_t i = 1; i < argv.size(); ++i) {
        if (argv[i] == "--config" && i + 1 < argv.size()) {
            a.config = argv[++i];
        } else if (argv[i] == "--map" && i + 1 < argv.size()) {
            a.map = argv[++i];
        } else if (argv[i] == "--tree" && i + 1 < argv.size()) {
            a.tree = argv[++i];
        } else if (argv[i] == "--save" && i + 1 < argv.size()) {
            a.save = argv[++i];
        } else if (argv[i] == "--course" && i + 1 < argv.size()) {
            a.course = argv[++i];
        } else if (argv[i] == "--watch") {
            a.watch = true;
        } else if (argv[i] == "--tasks") {
            while (i + 1 < argv.size() && argv[i + 1].rfind("--", 0) != 0) {
                a.tasks.push_back(argv[++i]);
            }
        } else {
            throw std::runtime_error("unknown or unfinished option " + argv[i]);
        }
    }
    if (a.config.empty()) {
        throw std::runtime_error("--config is missing");
    }
    if (a.watch && a.save.empty()) {
        throw std::runtime_error("--watch needs --save, where the map goes");
    }
    if (!kCourse.count(a.course)) {
        throw std::runtime_error("--course " + a.course +
                                 ": use ahead, left, right or behind");
    }
    return a;
}

Config load(const Args& a) {
    const auto file = YAML::LoadFile(a.config);
    for (const auto& w : check(file).warnings) {
        spdlog::warn(w);
    }
    Config cfg = parse_config(file);
    if (a.tasks.empty()) {
        return cfg;
    }
    keep_tasks(cfg, a.tasks);
    return cfg;
}

/** What was seen, and for the rest what the old map said. */
void save_seen(const std::string& path,
               const World& world,
               const std::optional<CourseMap>& old,
               const Pose& start,
               const Config& cfg) {
    CourseMap out = world.learned().to_start(start);
    if (out.props.empty()) {
        spdlog::warn("nothing seen, {} is not written", path);
        return;
    }
    std::string seen, kept, missing;
    for (const auto& p : cfg.props) {
        if (!world.props(p.name).empty()) {
            seen += " " + p.name;
            continue;
        }
        const size_t before = out.props.size();
        if (old) {
            std::copy_if(old->props.begin(), old->props.end(),
                         std::back_inserter(out.props),
                         [&](const auto& o) { return o.first == p.name; });
        }
        (out.props.size() > before ? kept : missing) += " " + p.name;
    }
    save_premap(path, out);
    spdlog::info("wrote {}. seen:{} | from the old map:{} | missing:{}", path,
                 seen, kept, missing);
}

/** Only looks on, until it is stopped. */
void watch(Pilot& pilot) {
    std::string before;
    try {
        while (true) {
            pilot.tick();
            std::string found;
            for (const auto& p : pilot.cfg().props) {
                found +=
                    fmt::format(" {} {}/{}", p.name,
                                pilot.world().props(p.name).size(), p.count);
            }
            if (found != before) {
                spdlog::info("found:{}", found);
                before = found;
            }
        }
    } catch (const RunOver&) {
        // stopped
    }
}

int run(int argc, char** argv) {
    // our own handler: the vehicle is told to stop before ROS shuts down
    rclcpp::InitOptions init;
    const Args a =
        parse(rclcpp::init_and_remove_ros_arguments(argc, argv, init));
    rclcpp::uninstall_signal_handlers();
    std::signal(SIGINT, [](int) { stop = true; });
    std::signal(SIGTERM, [](int) { stop = true; });
    Config cfg = load(a);
    if (a.watch) {
        cfg.time_limit_s = std::numeric_limits<double>::infinity();
    }
    const auto map =
        a.map.empty() ? std::nullopt : std::optional(load_premap(a.map, cfg));

    const auto node = std::make_shared<rclcpp::Node>("mission");
    RosRobot robot(node, cfg);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    // stops on the way out, also when something throws
    struct Spinning {
        rclcpp::Executor& executor;
        std::thread thread{[this] { executor.spin(); }};
        ~Spinning() {
            executor.cancel();
            thread.join();
        }
    };
    std::optional<Spinning> spinning(std::in_place, executor);

    const auto ready = [&] {
        return a.watch ? robot.has_odometry() : robot.ready();
    };
    for (int k = 0; !stop && !ready(); ++k) {
        if (k % 50 == 0) {
            spdlog::info("waiting for odometry{}",
                         a.watch ? "" : " and the waypoint manager");
        }
        std::this_thread::sleep_for(milliseconds(100));
    }
    if (!stop) {
        Pose start = robot.pose();
        start.yaw = wrap(start.yaw + rad(kCourse.at(a.course)));
        Pilot pilot(robot, cfg,
                    map ? std::optional(map->from_start(start)) : std::nullopt);
        int k = 0;
        robot.on_step = [&] {
            robot.stop = stop.load();
            if (k++ % 5 == 0) {
                robot.publish_markers(pilot);
            }
        };
        if (a.watch) {
            watch(pilot);
        } else {
            Report report;
            try {
                report = a.tree.empty() ? run_mission(pilot)
                                        : run_tree(pilot, a.tree, true);
            } catch (...) {
                robot.cancel();  // do not drive on without a mission
                std::this_thread::sleep_for(milliseconds(500));
                throw;
            }
            robot.cancel();
            std::this_thread::sleep_for(milliseconds(500));  // let it go out
            spdlog::info("mission {}: {}",
                         report.finished ? "finished" : "ended early",
                         report.text());
        }
        if (!a.save.empty()) {
            save_seen(a.save, pilot.world(), map, start, cfg);
        }
    }
    spinning.reset();
    rclcpp::shutdown();
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    spdlog::set_pattern("[%l] [%E.%F] [mission]: %v");
    try {
        return run(argc, argv);
    } catch (const std::exception& e) {
        spdlog::error(e.what());
        return 1;
    }
}
