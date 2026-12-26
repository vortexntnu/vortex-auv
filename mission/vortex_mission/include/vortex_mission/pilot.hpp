#ifndef VORTEX_MISSION__PILOT_HPP_
#define VORTEX_MISSION__PILOT_HPP_

#include <deque>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "vortex_mission/config.hpp"
#include "vortex_mission/robot.hpp"
#include "vortex_mission/route.hpp"
#include "vortex_mission/world.hpp"

/** Everything a task can tell the vehicle to do. Each call returns when it is
 * done and throws Failed when it cannot be done, so a task is a plain function
 * that reads from top to bottom. Meanwhile the world keeps up with what the
 * cameras see, and a task that takes too long is stopped by a TimeUp. */
namespace vortex::mission {

/** This try did not work. A task may catch it and do something else, else the
 * director decides whether it is worth another go. */
struct Failed : std::runtime_error {
    using std::runtime_error::runtime_error;
};
struct TimeUp : Failed {
    using Failed::Failed;
};

/** What a task remembers from one attempt to the next. */
struct Memory {
    std::vector<Vec2> places;  // rows passed, bins used
    std::set<std::string> used;
    std::optional<Vec2> way;    // along the rows
    Vec2 from{0, 0}, at{0, 0};  // this try: started here, busy with this one
    double done{0.0};           // share of its points it has got
};

struct Plane {
    Vec3 centre;
    Vec2 normal;
};

/** Where a tool should act: the point to hit, where the tool is then, which way
 * the vehicle faces, and how far off is still a hit. */
struct Aim {
    Vec3 hit, tool;
    double yaw;
    double room;
};

using Legs = std::vector<Pose>;

struct MoveOptions {
    std::optional<double> tol{}, yaw_tol{};
    double hold{0.0};
    double retarget_m{0.1};
    bool last_straight{false};       // no way around obstacles on the last leg
    std::function<bool()> enough{};  // stop early
};

struct FindOptions {
    std::function<bool()> until{};  // default: one is found
    std::optional<Pose> around{};   // look only near here
    double give_up{0.02};  // when the chance that it is still out there is less
};

struct PassOptions {
    std::optional<double> before{}, after{};
    /** Which way to go through, by default away from here. */
    std::optional<Vec2> along{};
};

inline constexpr double kSurface = -1.0;

class Pilot {
   public:
    Pilot(Robot& robot,
          const Config& cfg,
          const std::optional<CourseMap>& map = {});

    // ---- what is known
    Pose here() const { return robot_.pose(); }
    double now() const { return robot_.now(); }
    /** The nearest one found, or nullopt. */
    std::optional<Prop> seen(const std::string& prop) const;
    /** The same, but Failed when there is none. */
    Prop get(const std::string& prop) const;
    /** Tools of this kind not used yet. */
    int left(const std::string& tool) const;
    /** Which side the divider was on through the gate. */
    std::string divider_side{"right"};

    // ---- things to do
    void wait(double seconds);
    /** True as soon as it holds, false if it does not within this time. */
    bool wait_for(const std::function<bool()>& what, double seconds);
    /** Search until it is found, the likeliest places first. */
    void find(const std::string& prop, const FindOptions& options = {});
    /** Go and look at it until its position is good. */
    void look_at(const std::function<Prop()>& prop, double from_m = 0.0);
    /** Drive through poses. They are worked out again every second. */
    void go(const std::function<Legs()>& to, const MoveOptions& options = {});
    void go(const Pose& to, const MoveOptions& options = {});
    void depth(double z);
    void turn(double yaw);
    /** Turn on the spot, all the way round this many times. */
    void spin(double turns);
    /** Line up in front of an opening and go straight through. */
    void pass(const std::function<Plane()>& opening,
              const PassOptions& options = {});
    /** Aim a tool at part of a prop and use it. */
    void use(const std::string& tool,
             const std::function<Prop()>& prop,
             const std::function<Aim(const Prop&)>& aim);
    void log(const std::string& msg) { robot_.log(msg); }

    // ---- for the mission, not for tasks
    void tick();
    /** One step of the vehicle and of what is known. */
    void step();
    /** Set: tick() calls this in place of step(), which the tree does. */
    std::function<void()> pause{};
    void start_task(const std::string& name, double seconds);
    const Config& cfg() const { return cfg_; }
    World& world() { return world_; }
    const World& world() const { return world_; }
    /** How much slower than planned moves really are. */
    double pace() const { return pace_.value_or(1.0); }
    const std::string& doing() const { return doing_; }
    const Pose& start() const { return start_; }
    double started_at() const { return t0_; }
    const std::optional<Vec3>& aiming_at() const { return aiming_at_; }

   private:
    struct Sent {
        Legs legs;
        std::vector<size_t> of;  // the leg asked for each belongs to
    };
    Sent send(const Legs& legs, size_t first, const MoveOptions& options);
    void back_out();
    bool aim_once(const std::string& tool,
                  const std::function<Prop()>& prop,
                  const std::function<Aim(const Prop&)>& aim);
    void doing(const std::string& what);

    Robot& robot_;
    const Config& cfg_;
    World world_;
    Pose start_;
    double t0_, deadline_{std::numeric_limits<double>::infinity()};
    std::optional<double> pace_;
    std::deque<Pose> trail_;
    std::vector<std::pair<double, Obstacle>> bumps_;
    std::map<std::string, int> used_;
    std::string task_, doing_;
    std::optional<Vec3> aiming_at_;
};

}  // namespace vortex::mission

#endif  // VORTEX_MISSION__PILOT_HPP_
