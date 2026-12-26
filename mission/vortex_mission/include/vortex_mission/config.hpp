#ifndef VORTEX_MISSION__CONFIG_HPP_
#define VORTEX_MISSION__CONFIG_HPP_

#include <yaml-cpp/yaml.h>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "vortex_mission/geometry.hpp"

/** What a mission file says. Every field is explained in config/robosub.yaml.
 */
namespace vortex::mission {

using Names = std::vector<std::string>;

/** Something the detector has a name for. */
struct ClassConfig {
    std::string name, kind;
    bool down_camera{false};
    double vote{1.0}, solid{0.0}, radius{0.0};
    int type{-1};
    std::vector<int> subtype;
};

/** A thing on the course with a known shape: parts at fixed places in its own
 * frame (x through it, y to the right, z down). */
struct PropConfig {
    struct Part {
        std::string what;  // a class, or a kind when the label is not known
        Vec3 at;
    };
    std::string name;
    std::vector<Part> parts;
    int count{1};
    bool mirror{false};
    bool one_sided{false};  // nothing to see from behind
    Names needs;
    std::vector<Vec2> solid;
    double solid_radius{0.0};
    std::optional<double> solid_top;  // driven over when higher than this
    double view_m{2.5}, sees_m{6.0}, spread_m{0.5};
    bool down_camera{false};
};

struct ToolConfig {
    Vec3 offset{Vec3::Zero()}, line_up{Vec3::Zero()};
    double radius{0.0}, sink{0.0};
    int count{2};
};

struct CameraConfig {
    double hfov{0.0}, vfov{0.0};  // [rad]
    Vec3 offset{Vec3::Zero()};
};

struct VehicleConfig {
    double speed, turn_rate, stuck_s, pos_tol, yaw_tol, clearance;
    double min_depth, max_depth, view_altitude;
    Vec3 size;
    CameraConfig front, down;
    std::map<std::string, ToolConfig> tools;
};

struct WorldConfig {
    int min_hits;
    double tentative_s, wander, measured_std;
    double map_sigma, start_sigma, turn_sigma, stray;
};

struct MovesConfig {
    bool smooth_path;
    double before_m, after_m, run_out_m, pass_tol_m;
    double aim_std, aim_miss_m, aim_max_s;
};

/** A task: what the director needs, and the settings of its own function. */
struct TaskConfig {
    std::string name, run, prop, pinger;
    double points, seconds, chance;
    Names after;
    bool last;
    YAML::Node settings;
    std::string role;

    template <typename T>
    T get(const std::string& key) const {
        const auto n = settings[key];
        if (!n) {
            throw std::runtime_error("task " + name + ": " + key +
                                     " is missing");
        }
        return n.as<T>();
    }
    template <typename T>
    T get(const std::string& key, const T& fallback) const {
        const auto n = settings[key];
        return n ? n.as<T>() : fallback;
    }
    /** A list of names, with {role} filled in. */
    Names names(const std::string& key) const;
};

struct Config {
    VehicleConfig vehicle;
    WorldConfig world;
    MovesConfig moves;
    std::string role;
    double time_limit_s, start_depth, points_per_minute;
    bool random_pinger;
    /** Time only pays once one task of each of these groups is done. */
    std::vector<Names> time_pays_after;
    std::vector<ClassConfig> classes;
    std::vector<PropConfig> props;
    std::vector<TaskConfig> tasks;

    const ClassConfig* find_class(const std::string& name) const;
    const PropConfig* find_prop(const std::string& name) const;
};

struct CheckResult {
    Names errors, warnings;
};

/** Mistakes in a mission file, each one line that says what to change. */
CheckResult check(const YAML::Node& file);

/** Throws std::runtime_error with everything check() finds wrong. */
Config parse_config(const YAML::Node& file);

/** A rough map: where the vehicle starts and about where each prop is. */
/** Leaves the other tasks out. Throws when there is no such task. */
void keep_tasks(Config& cfg, const Names& names);

/** Where each prop roughly is. */
struct CourseMap {
    std::vector<std::pair<std::string, Pose>> props;

    /** From the start's view (x towards the course) to odometry. Depths stay.
     */
    CourseMap from_start(const Pose& start) const;
    /** And back. */
    CourseMap to_start(const Pose& start) const;
};

/** premap.yaml: objects in the start frame. */
CourseMap load_premap(const std::string& path, const Config& cfg);
/** An older file there is kept as .old. */
void save_premap(const std::string& path, const CourseMap& map);

}  // namespace vortex::mission

#endif  // VORTEX_MISSION__CONFIG_HPP_
