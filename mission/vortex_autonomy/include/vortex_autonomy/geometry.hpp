#ifndef VORTEX_AUTONOMY__GEOMETRY_HPP_
#define VORTEX_AUTONOMY__GEOMETRY_HPP_

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

namespace vortex::autonomy {

using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;

inline constexpr double kPi = std::numbers::pi;

inline double rad(double deg) {
    return deg * (kPi / 180.0);
}

inline double deg(double rad) {
    return rad * (180.0 / kPi);
}

/** To [-pi, pi). */
inline double wrap(double a) {
    double m = std::fmod(a + kPi, 2 * kPi);
    return (m < 0 ? m + 2 * kPi : m) - kPi;
}

/** A pose in the odom frame (NED: x north, y east, z down = depth). */
struct Pose {
    double x{0.0}, y{0.0}, z{0.0}, yaw{0.0};

    Vec2 xy() const { return {x, y}; }
    Vec3 xyz() const { return {x, y, z}; }
    double dist_xy(const Pose& o) const { return std::hypot(o.x - x, o.y - y); }
    double dist(const Pose& o) const {
        return std::sqrt((o.x - x) * (o.x - x) + (o.y - y) * (o.y - y) +
                         (o.z - z) * (o.z - z));
    }
    /** local is expressed in this pose's frame (x forward, y right). */
    Pose compose(const Pose& local) const {
        const double c = std::cos(yaw), s = std::sin(yaw);
        return {x + c * local.x - s * local.y, y + s * local.x + c * local.y,
                z + local.z, wrap(yaw + local.yaw)};
    }
    /** p expressed in this pose's frame. */
    Pose to_local(const Pose& p) const {
        const double c = std::cos(yaw), s = std::sin(yaw);
        const double dx = p.x - x, dy = p.y - y;
        return {c * dx + s * dy, -s * dx + c * dy, p.z - z, wrap(p.yaw - yaw)};
    }
    double bearing_to(const Pose& o) const {
        return std::atan2(o.y - y, o.x - x);
    }
    Pose with_z(double v) const { return {x, y, v, yaw}; }
    Pose with_yaw(double v) const { return {x, y, z, v}; }
    Pose moved(double dx, double dy) const { return {x + dx, y + dy, z, yaw}; }
};

inline Pose pose_at(const Vec3& p, double yaw = 0.0) {
    return {p.x(), p.y(), p.z(), yaw};
}

inline Vec2 heading(double yaw) {
    return {std::cos(yaw), std::sin(yaw)};
}

/** To the right of a direction (z down). */
inline Vec2 right_of(const Vec2& n) {
    return {-n.y(), n.x()};
}

/** Median of each axis. points must not be empty. */
inline Vec3 median(const std::vector<Vec3>& points) {
    Vec3 out;
    for (int i = 0; i < 3; ++i) {
        std::vector<double> v;
        for (const auto& p : points) {
            v.push_back(p[i]);
        }
        std::sort(v.begin(), v.end());
        const size_t n = v.size();
        out[i] = n % 2 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
    }
    return out;
}

}  // namespace vortex::autonomy

#endif  // VORTEX_AUTONOMY__GEOMETRY_HPP_
