#ifndef VORTEX_AUTONOMY__CONFIG_HPP_
#define VORTEX_AUTONOMY__CONFIG_HPP_

#include <yaml-cpp/yaml.h>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "vortex_autonomy/geometry.hpp"

namespace vortex::autonomy {

/** One perception class. The fields are explained in config/robosub.yaml. */
struct ClassConfig {
    std::string name;
    std::string group;
    bool down_camera{false};
    int max_count{1};
    double view_distance{2.5};
    double min_separation{0.5};
    double vote{1.0};
    double radius{0.0};
    double obstacle_radius{0.0};
    std::vector<Vec2> obstacle_points;
    int type{-1};
    std::vector<int> subtype;
};

struct AreaConfig {
    std::string name;
    std::vector<std::string> classes;
    int count{1};
    double radius{2.0};
};

struct ToolConfig {
    Vec3 offset{Vec3::Zero()};
    Vec3 line_up{Vec3::Zero()};
    double radius{0.0};
    double sink{0.0};
};

struct CameraConfig {
    double hfov{0.0}, vfov{0.0};  // [rad]
    Vec3 offset{Vec3::Zero()};
};

struct VehicleConfig {
    double speed, stuck_s, pos_tol, yaw_tol, clearance, min_depth, max_depth;
    Vec3 size;
    CameraConfig front, down;
    double view_altitude;
    std::map<std::string, ToolConfig> tools;
};

struct WorldConfig {
    int min_hits;
    double tentative_timeout_s, process_noise, measure_std_m;
    double map_sigma, map_start_sigma, map_rot_sigma;
    bool map_gate;
};

struct SearchConfig {
    double no_map_ahead_m, front_extra_m, down_spacing_m;
    std::vector<double> sweep_deg, circle_deg;
    int down_points;
};

struct MovesConfig {
    bool smooth_path;
    double line_up_m, pass_after_m, run_out_m, pass_tol_m;
    double aim_look_s, aim_miss_m, aim_max_s;
    double back_out_m, back_out_s;
};

/** A task: what every task has, and the settings of its own template. */
struct TaskConfig {
    std::string name, template_name, area;
    double budget_s, min_s;
    int attempts;
    bool final;
    YAML::Node settings;
};

struct MissionConfig {
    std::string role, default_divider_side;
    double time_limit_s, reserve_s, start_depth;
    std::vector<TaskConfig> tasks;
};

/** A mission file. Classes and areas keep the order of the file. */
struct Config {
    VehicleConfig vehicle;
    WorldConfig world;
    SearchConfig search;
    MovesConfig moves;
    MissionConfig mission;
    std::vector<ClassConfig> classes;
    std::vector<AreaConfig> areas;

    const ClassConfig* find_class(const std::string& name) const;
    const AreaConfig* find_area(const std::string& name) const;
};

/** Throws std::runtime_error with everything check() finds wrong. */
Config parse_config(const YAML::Node& file);

struct CheckResult {
    std::vector<std::string> errors, warnings;
};

/** Mistakes in a mission file, each one line that says what to change. */
CheckResult check(const YAML::Node& file);

/** A rough map: where the vehicle starts, and where each area is. */
struct CourseMap {
    Pose start;
    std::vector<std::pair<std::string, Pose>> areas;
};

/** premap.yaml, objects in the start frame. */
CourseMap load_premap(const std::string& path);

}  // namespace vortex::autonomy

#endif  // VORTEX_AUTONOMY__CONFIG_HPP_
