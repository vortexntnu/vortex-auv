#ifndef VORTEX_MISSION__ROUTE_HPP_
#define VORTEX_MISSION__ROUTE_HPP_

#include <vector>

#include "vortex_mission/world.hpp"

namespace vortex::mission {

/** Something solid, an upright cylinder with the vehicle's own size added. */
struct Obstacle {
    Vec2 at;
    double radius;
    double over{-1e9};  // as deep as the vehicle may be right above it
};

std::vector<Obstacle> obstacles(const World& world, const Config& cfg);

/** Poses to drive from start to goal (goal included): the shortest way around
 * the obstacles. A goal too close to one is moved out of its space. Over one
 * that is lower it goes up before and down after. */
std::vector<Pose> route(const Pose& start,
                        const Pose& goal,
                        const std::vector<Obstacle>& obs);

/** The segment p-q passes inside an obstacle. Starting inside one is fine as
 * long as the move does not go closer to it. */
bool blocked(const Vec2& p, const Vec2& q, const std::vector<Obstacle>& obs);

}  // namespace vortex::mission

#endif  // VORTEX_MISSION__ROUTE_HPP_
