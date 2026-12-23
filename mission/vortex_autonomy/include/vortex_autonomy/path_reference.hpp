#ifndef VORTEX_AUTONOMY__PATH_REFERENCE_HPP_
#define VORTEX_AUTONOMY__PATH_REFERENCE_HPP_

#include <optional>
#include <vector>

#include "vortex_autonomy/geometry.hpp"

namespace vortex::autonomy {

/** A point that glides along straight legs: cruises, slows for sharp corners,
 * for a vehicle that falls behind, and to a stop at the last point. A new path
 * starts from where the point is and keeps the speed it has. */
class PathReference {
   public:
    /** at: where the reference is, for the first path. */
    void start(const std::vector<Vec3>& points, const Vec3& at);
    /** Move on by dt [s], given where the vehicle is. Returns the point. */
    Vec3 step(double dt, const Vec3& vehicle);
    /** Where it can come to rest, along the way it moves. */
    Vec3 stopping_point() const;

    Vec3 at() const { return at_.value_or(Vec3::Zero()); }
    double speed() const { return v_; }
    /** Which leg it is on. */
    size_t index() const { return i_; }
    bool on_last_leg() const { return i_ + 1 == legs_.size(); }

   private:
    double corner_speed(size_t i) const;

    static constexpr double kSpeed = 0.3;   // [m/s]
    static constexpr double kAccel = 0.15;  // [m/s^2]
    static constexpr double kBehind = 0.6;  // slows when this far away [m]
    static constexpr double kBeside = 0.15;

    std::optional<Vec3> at_;
    double v_{0.0};
    std::vector<Vec3> legs_;
    size_t i_{0};
    Vec3 dir_{Vec3::Zero()};
};

/** PathReference through a fast third order filter: pose, and the velocity that
 * belongs to it, without jumps. This is what the controller follows. */
class SmoothReference {
   public:
    void start(const std::vector<Pose>& legs, const Pose& vehicle);
    /** Brake along the way it moves. */
    void stop();
    void step(double dt, const Vec3& vehicle);

    bool started() const { return started_; }
    Pose pose() const { return pose_at(p_, yaw_); }
    const Vec3& velocity() const { return vel_; }
    double yaw_velocity() const { return yaw_vel_; }
    const PathReference& path() const { return path_; }

   private:
    static constexpr double kOmega = 3.0;      // [rad/s]
    static constexpr double kTurnRate = 0.35;  // [rad/s]
    static constexpr double kTurnAccel = 0.2;  // [rad/s^2]

    PathReference path_;
    bool started_{false};
    Vec3 p_{Vec3::Zero()}, vel_{Vec3::Zero()}, acc_{Vec3::Zero()};
    double yaw_{0.0}, yaw_vel_{0.0};
    std::vector<double> yaw_goals_;
};

}  // namespace vortex::autonomy

#endif  // VORTEX_AUTONOMY__PATH_REFERENCE_HPP_
