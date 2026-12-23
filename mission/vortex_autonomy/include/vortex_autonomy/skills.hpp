#ifndef VORTEX_AUTONOMY__SKILLS_HPP_
#define VORTEX_AUTONOMY__SKILLS_HPP_

#include <deque>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "vortex_autonomy/bt.hpp"
#include "vortex_autonomy/robot.hpp"
#include "vortex_autonomy/world.hpp"

/** Skills: the blocks every task is built from. A skill only knows classes,
 * geometry from the config (camera, tools, object sizes) and what the world
 * model has seen. Nothing here knows about a specific task or course. */
namespace vortex::autonomy {

/** Mission state shared between tasks. */
struct Blackboard {
    std::string role;
    double t0{0.0};  // when the mission started
    Pose start;      // and where
    /** How much slower than planned moves really are. */
    std::optional<double> pace;
    /** Side the divider was on through the first opening. */
    std::optional<std::string> divider_side;
    std::deque<Pose> trail;   // the way we came
    std::optional<Vec3> aim;  // what a tool is aimed at, for pictures
    std::vector<std::pair<std::string, bool>> results;  // task -> done
};

/** Everything a node may use. */
struct Ctx {
    Robot& robot;
    World& world;
    const Config& cfg;
    Blackboard bb{};

    void log(const std::string& msg) { robot.log(msg); }
    /** {role} filled in with the role chosen now. */
    std::string with_role(std::string name) const;
    std::vector<std::string> with_role(std::vector<std::string> names) const;
};

using Pick = std::function<TrackPtr(Ctx&)>;
using Legs = std::vector<Pose>;

/** Asks for the surface; every other depth is kept inside the limits. */
inline constexpr double kSurface = -1.0;

/** Unit normal of a flat object, pointing from the robot's side through it. */
Vec2 normal_toward(const Track& tr, const Ctx& ctx);

struct GoToOptions {
    std::optional<double> tol{}, yaw_tol{};  // the vehicle's own if not set
    double hold{0.0};
    /** Follow a target that moved more than this [m]. */
    double retarget_m{0.25};
    /** Leave the last leg straight: going between props is its point. */
    bool free_last{false};
    /** Done early, still moving, when this holds: the next move takes over. */
    Check enough{};
};

/** Drive through poses. The target is asked for again every second, so one that
 * is still being refined by new detections is followed. Legs are routed around
 * props already seen. No legs: failure. */
NodePtr go_to(const std::string& name,
              std::function<Legs(Ctx&)> target,
              GoToOptions options = {});

NodePtr depth(const std::string& name, double z, GoToOptions options = {});
NodePtr turn(const std::string& name, std::function<double(Ctx&)> yaw);
/** Turns in place, in 120 degree steps. */
NodePtr spin(const std::string& name, double turns);

/** Succeeds as soon as found(ctx); otherwise searches where the area most
 * likely is: look from a view point, sweep the heading, then circle it (front
 * camera) or fly a square spiral over it (down camera). found empty: any of the
 * classes will do. */
NodePtr find(const std::string& name,
             const std::string& area,
             std::vector<std::string> classes,
             Check found = nullptr);

struct MeasureOptions {
    double seconds{8.0};
    /** Already closer than this, only turn to it: backing off to the view point
     * could lead into props just passed. */
    double stay_m{0.0};
    /** Do not stop for an object that is measured well already. Only when its
     * position is all that matters: what hangs next to it may not be seen. */
    bool flow{false};
};

/** Look at an object from a good view point until its estimate settles. Never
 * fails just because it stays a bit noisy: the next move uses the best estimate
 * anyway. */
NodePtr measure(const std::string& name,
                Pick pick,
                MeasureOptions options = {});

struct Plane {
    Vec3 centre;
    Vec2 normal;
};

struct CrossOptions {
    std::function<double(Ctx&)> depth{};  // the centre's own if not set
    std::optional<double> before{}, after{};
    /** Cross in the direction of the mission's start (return home). From the
     * wrong side it first goes around the end of the obstacle, span wide. */
    bool toward_start{false};
    double span{3.0};
};

/** Cross a plane (gate half, slalom row) along its normal: line up in front of
 * it first, then drive straight through. The direction is fixed when the move
 * starts, so it never turns back once the vehicle is past the plane. */
NodePtr cross_plane(const std::string& name,
                    std::function<std::optional<Plane>(Ctx&)> pick,
                    CrossOptions options = {});

struct ToolTarget {
    Vec3 at;
    double yaw;
};

/** Put a tool on a point given by target(ctx, track), hold still, then use it.
 * Lined up from a little way off first, so the last move is short. */
NodePtr use_tool(const std::string& name,
                 Pick pick,
                 const std::string& tool,
                 std::function<ToolTarget(Ctx&, const Track&)> target);

/** Short search: look ahead from a point, then to each side. */
NodePtr look_ahead(const std::string& name,
                   std::function<Pose(Ctx&)> ahead,
                   Check found);

}  // namespace vortex::autonomy

#endif  // VORTEX_AUTONOMY__SKILLS_HPP_
