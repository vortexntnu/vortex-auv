#include <spdlog/spdlog.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <stdexcept>
#include <thread>

#include "ros_robot.hpp"

/** Runs a mission file on the vehicle:
 *   autonomy --config robosub.yaml [--map premap.yaml] [--tasks gate slalom] */
namespace {

using namespace vortex::autonomy;  // NOLINT(build/namespaces)
using std::chrono::milliseconds;

std::atomic<bool> stop{false};

struct Args {
    std::string config, map;
    std::vector<std::string> tasks;
};

Args parse(const std::vector<std::string>& argv) {
    Args a;
    for (size_t i = 1; i < argv.size(); ++i) {
        if (argv[i] == "--config" && i + 1 < argv.size()) {
            a.config = argv[++i];
        } else if (argv[i] == "--map" && i + 1 < argv.size()) {
            a.map = argv[++i];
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
    auto& tasks = cfg.mission.tasks;
    for (const auto& name : a.tasks) {
        if (std::none_of(tasks.begin(), tasks.end(),
                         [&](const auto& t) { return t.name == name; })) {
            throw std::runtime_error("--tasks: no task named " + name);
        }
    }
    std::erase_if(tasks, [&](const auto& t) {
        return !std::count(a.tasks.begin(), a.tasks.end(), t.name);
    });
    return cfg;
}

int run(int argc, char** argv) {
    // our own handler: the vehicle is told to stop before ROS shuts down
    rclcpp::InitOptions init;
    const Args a =
        parse(rclcpp::init_and_remove_ros_arguments(argc, argv, init));
    rclcpp::uninstall_signal_handlers();
    std::signal(SIGINT, [](int) { stop = true; });
    std::signal(SIGTERM, [](int) { stop = true; });
    const Config cfg = load(a);
    const auto map =
        a.map.empty() ? std::nullopt : std::optional(load_premap(a.map));

    const auto node = std::make_shared<rclcpp::Node>("autonomy");
    RosRobot robot(node, cfg);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spinning([&] { executor.spin(); });

    for (int k = 0; !stop && !robot.ready(); ++k) {
        if (k % 50 == 0) {
            spdlog::info("waiting for odometry and the waypoint manager");
        }
        std::this_thread::sleep_for(milliseconds(100));
    }
    if (!stop) {
        Mission mission(robot, cfg, map);
        auto next = std::chrono::steady_clock::now();
        for (int k = 0; !stop && mission.step() == Status::running; ++k) {
            if (k % 5 == 0) {
                robot.publish_markers(mission);
            }
            next = std::max(next + milliseconds(100),
                            std::chrono::steady_clock::now());
            std::this_thread::sleep_until(next);
        }
        robot.cancel();
        std::this_thread::sleep_for(milliseconds(500));  // let it go out
        spdlog::info("mission {}: {}", stop ? "stopped" : "finished",
                     mission.summary());
    }
    executor.cancel();
    spinning.join();
    rclcpp::shutdown();
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    spdlog::set_pattern("[%l] [%E.%F] [autonomy]: %v");
    try {
        return run(argc, argv);
    } catch (const std::exception& e) {
        spdlog::error(e.what());
        return 1;
    }
}
