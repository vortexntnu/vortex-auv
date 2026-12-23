#ifndef VORTEX_AUTONOMY__ROBOT_HPP_
#define VORTEX_AUTONOMY__ROBOT_HPP_

#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "vortex_autonomy/world.hpp"

namespace vortex::autonomy {

enum class NavState { idle, running, succeeded, failed };

/** What a mission needs from a vehicle: the real one, or the mock's. */
class Robot {
   public:
    virtual ~Robot() = default;

    virtual double now() const = 0;
    virtual Pose pose() const = 0;
    /** Where the controller is told to be right now, if anyone says so. */
    virtual std::optional<Pose> reference() const = 0;

    /** Drive through legs. hold: stay this long at the last one [s].
     * pass_tol: how near the others are passed. */
    virtual void go_to(const std::vector<Pose>& legs,
                       double tol,
                       double yaw_tol,
                       double hold,
                       double pass_tol) = 0;
    virtual NavState nav_state() const = 0;
    /** Which of the legs it is on. */
    virtual size_t nav_index() const = 0;
    virtual void cancel() = 0;

    /** Uses a tool. False: it did not work. */
    virtual bool actuate(const std::string& tool) = 0;

    /** Camera frames since the last call: time and detections. */
    virtual std::vector<std::pair<double, std::vector<Detection>>>
    poll_detections() = 0;
    virtual void log(const std::string& msg) = 0;
};

}  // namespace vortex::autonomy

#endif  // VORTEX_AUTONOMY__ROBOT_HPP_
