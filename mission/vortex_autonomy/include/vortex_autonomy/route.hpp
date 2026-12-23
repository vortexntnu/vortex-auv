#ifndef VORTEX_AUTONOMY__ROUTE_HPP_
#define VORTEX_AUTONOMY__ROUTE_HPP_

#include <vector>

#include "vortex_autonomy/world.hpp"

/** Keeps moves clear of props already seen. Every confirmed object of a class
 * with obstacle_radius is a vertical cylinder; obstacle_points puts the
 * cylinders at offsets in the object's frame instead (x along its normal, y to
 * the side), for parts that are not detected themselves, e.g. gate posts. */
namespace vortex::autonomy {

struct Obstacle {
    Vec2 at;
    double radius;  // with the vehicle's own size
};

std::vector<Obstacle> obstacles(const World& world,
                                const Config& cfg,
                                const Pose& robot);

/** Poses to drive from start to goal (goal included): the shortest way around
 * the obstacles. A goal too close to one is moved out of its space. */
std::vector<Pose> route(const Pose& start,
                        const Pose& goal,
                        const std::vector<Obstacle>& obs);

/** The segment p-q passes inside an obstacle. Starting inside one is fine as
 * long as the move does not go closer to it. */
bool blocked(const Vec2& p, const Vec2& q, const std::vector<Obstacle>& obs);

}  // namespace vortex::autonomy

#endif  // VORTEX_AUTONOMY__ROUTE_HPP_
