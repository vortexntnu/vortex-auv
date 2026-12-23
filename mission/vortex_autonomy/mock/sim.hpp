#ifndef MISSION__VORTEX_AUTONOMY__MOCK__SIM_HPP_
#define MISSION__VORTEX_AUTONOMY__MOCK__SIM_HPP_

#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "elements.hpp"
#include "rng.hpp"
#include "vortex_autonomy/config.hpp"
#include "vortex_autonomy/path_reference.hpp"
#include "vortex_autonomy/robot.hpp"

/** Random courses, a vehicle with odometry drift, noisy cameras and a judge
 * that scores the run with the handbook's point table. It runs the real mission
 * tree in simulated time, so a batch of courses answers "is this change
 * better?" in seconds. */
namespace vortex::autonomy::mock {

/** A layout, plus what the run needs around it: start pose (coin flip), pool
 * walls, decoys (props of a neighbouring course: visible and solid, never
 * scored). */
struct Course {
    /** profile: robosub, random, or a course file (.yaml). */
    Course(const std::string& profile, uint32_t seed, bool decoys = true);
    /** decoys_from: profile of the neighbouring course, none if empty. */
    Course(Layout layout, uint32_t seed, const std::string& decoys_from = "");

    Layout layout;
    Pose start;
    std::vector<ObjPtr> decoys;
    std::vector<ObjPtr> objs;           // all of them, decoys last
    double x_min, x_max, y_min, y_max;  // pool walls
    /** Label -> those it can be mistaken for. */
    std::map<std::string, std::vector<std::string>> confused;
};

/** The map a team member would sketch from the deck: right order, each area off
 * by about sigma, the whole sketch a little turned. */
CourseMap drawn_map(const Course& course,
                    uint32_t seed,
                    double sigma,
                    double turn_deg);

/** What is made worse than normal. Set with --set mock.<name>=<value>. */
struct Faults {
    double omega{0.0};  // of the reference filter; 0: 0.8, or 3 with a path
    double lag_s{0.8};
    double miss{0.0};                 // share of the detections lost
    double tool_fail{0.0};            // share of the shots that do nothing
    double blackout_s{0.0};           // cameras out, this long in every minute
    std::vector<std::string> unseen;  // classes with one that is never seen
    double track_std_m{0.04}, track_std_deg{1.5};
    double steady_m{0.025};           // the controller settles this far off
    double sway_m{0.0}, sway_s{8.0};  // rows of posts swing
    double drift_m_per_sqrt_s{0.0};   // odometry that wanders standing still
    double drift{1.0};
};

struct Point {
    double t;
    std::string what;
    int points;
};

struct Collision {
    double t;
    std::string with, during;
};

/** Scores the run: each element scores itself, the judge keeps what they share,
 * with the RoboSub 2026 rules. */
class Judge {
   public:
    Judge(Course& course,
          const std::string& role,
          const Vec3& vehicle_size,
          Rng& rng);

    void update(const Pose& vehicle, double t);
    bool actuate(const std::string& tool,
                 const Pose& tool_at,
                 const Pose& vehicle,
                 const Vec3& velocity);

    void add(const std::string& what, int points);
    bool touched(const Element& e) const;
    /** Was the divider of the first opening on the vehicle's right? */
    std::optional<bool> divider_right() const;
    int max_points() const;
    int score(double end_t, double time_limit) const;

    std::string role;
    Rng& rng;
    int markers{0}, torpedoes{0};
    bool scored_tool{false};
    std::optional<double> breached;  // surfaced outside an area, then
    std::vector<Point> points;
    std::vector<Collision> collisions;
    /** What the mission is doing, for the log. */
    std::function<std::string()> doing;

   private:
    void collide(const Pose& vehicle);

    Course& course_;
    Vec3 half_;
    double t_{0.0};
    std::optional<Pose> last_;
    std::set<std::string> touching_;
};

class MockRobot : public Robot {
   public:
    /** difficulty: scale of noise, drift and false hits. */
    MockRobot(Course& course,
              uint32_t seed,
              const Config& cfg,
              const Faults& faults,
              double difficulty);

    double now() const override { return t_; }
    Pose pose() const override { return drift_.compose(true_); }
    std::optional<Pose> reference() const override {
        return Pose{ref_[0][0], ref_[0][1], ref_[0][2], ref_[0][3]};
    }
    void go_to(const std::vector<Pose>& legs,
               double tol,
               double yaw_tol,
               double hold,
               double pass_tol) override;
    NavState nav_state() const override { return state_; }
    size_t nav_index() const override { return goal_i_; }
    void cancel() override;
    bool actuate(const std::string& tool) override;
    std::vector<std::pair<double, std::vector<Detection>>> poll_detections()
        override {
        return std::exchange(frames_, {});
    }
    void log(const std::string& msg) override;

    /** 0.1 s of simulated time. */
    void step();
    const Pose& true_pose() const { return true_; }

    Judge judge;
    bool verbose{false};

   private:
    using Vec4 = Eigen::Vector4d;

    void move();
    void follow_reference(const Vec4& goal);
    double lookahead() const;
    std::vector<Detection> sense();
    std::vector<Detection> ping();
    /** Where the camera sees an object, if it does. */
    std::optional<Vec3> in_view(const Obj& o) const;

    static constexpr double kDt = 0.1;

    Course& course_;
    const Config& cfg_;
    Faults f_;
    double k_;
    Rng rng_;
    Rng sway_rng_;  // its own, so the rest of the run stays the same
    double t_{0.0};
    Pose true_;
    Pose drift_;  // odometry = drift o true
    Vec3 velocity_{Vec3::Zero()};

    std::optional<PathReference> path_;
    double omega_;
    std::array<Vec4, 3> ref_;  // x y z yaw: position, velocity, acceleration
    Vec4 ref_goal_;
    Vec4 track_err_{Vec4::Zero()};
    Vec3 steady_;
    double yaw_rate_bias_, drift_per_m_, range_scale_;

    /** Errors that last: every prop has its own fixed bias this run, and glare
     * blinds it for a while now and then. */
    struct Sight {
        Vec3 bias;
        double blind_until{0.0};
        bool unseen{false};
    };
    std::vector<Sight> sight_;  // one for each of the course's objs

    std::vector<Pose> goal_;
    size_t goal_i_{0};
    double tol_{0.2}, yaw_tol_{0.2}, pass_tol_{0.35}, hold_{0.0}, held_{0.0};
    NavState state_{NavState::idle};
    std::vector<std::pair<double, std::vector<Detection>>> frames_;
    double next_camera_{0.0}, next_ping_{0.0};
};

}  // namespace vortex::autonomy::mock

#endif  // MISSION__VORTEX_AUTONOMY__MOCK__SIM_HPP_
