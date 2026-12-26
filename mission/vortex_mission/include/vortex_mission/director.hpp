#ifndef VORTEX_MISSION__DIRECTOR_HPP_
#define VORTEX_MISSION__DIRECTOR_HPP_

#include <vector>

#include "vortex_mission/geometry.hpp"

/** Decides what to do next: the order of tasks worth the most points in the
 * time left, tasks left out when they are not worth their time. Worked out
 * again after every task, so a failure, a slow vehicle or a prop that turned
 * out to be elsewhere changes the plan. */
namespace vortex::mission {

struct Job {
    Vec2 at;
    double points;                // still to be won
    double chance;                // of winning them
    double seconds;               // the task itself, without the way there
    std::vector<size_t> after{};  // jobs that must be done first
    bool last{false};             // going home
};

/** Indices of jobs, in order. pay: points for every second not used. */
std::vector<size_t> plan(const std::vector<Job>& jobs,
                         const Vec2& here,
                         double time_left,
                         double speed,
                         double pay);

}  // namespace vortex::mission

#endif  // VORTEX_MISSION__DIRECTOR_HPP_
