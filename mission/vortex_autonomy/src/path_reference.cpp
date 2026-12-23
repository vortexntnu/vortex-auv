#include "vortex_autonomy/path_reference.hpp"

namespace vortex::autonomy {

void PathReference::start(const std::vector<Vec3>& points, const Vec3& at) {
    if (!at_ || legs_.empty()) {
        at_ = at;
    }
    legs_ = points;
    i_ = 0;
    const Vec3 d = legs_[0] - *at_;
    const double n = d.norm();
    // what of the speed points the new way
    v_ *= n > 1e-6 ? std::max(0.0, dir_.dot(d) / n) : 0.0;
}

double PathReference::corner_speed(size_t i) const {
    if (i + 1 >= legs_.size()) {
        return 0.0;
    }
    const Vec3 a = legs_[i] - (i ? legs_[i - 1] : *at_);
    const Vec3 b = legs_[i + 1] - legs_[i];
    const double n = a.norm() * b.norm();
    return n > 1e-9 ? kSpeed * std::max(0.3, a.dot(b) / n) : kSpeed;
}

Vec3 PathReference::stopping_point() const {
    return at() + dir_ * v_ * v_ / (2 * kAccel);
}

Vec3 PathReference::step(double dt, const Vec3& vehicle) {
    double left = 0.0, allowed = kSpeed;
    Vec3 p = *at_;
    for (size_t i = i_; i < legs_.size(); ++i) {
        // able to brake for everything ahead
        left += (legs_[i] - p).norm();
        p = legs_[i];
        const double corner = corner_speed(i);
        allowed =
            std::min(allowed, std::sqrt(corner * corner + 2 * kAccel * left));
    }
    const Vec3 away = *at_ - vehicle;
    allowed *= std::clamp(2.0 - away.norm() / kBehind, 0.0, 1.0);
    // Beside the line it slows down, so the vehicle is on it before it goes far
    // along it. Never to a stop: a steady current may hold it off.
    const double beside = (away - away.dot(dir_) * dir_).norm();
    allowed *= std::clamp(2.0 - beside / kBeside, 0.15, 1.0);
    v_ += std::max(-2 * kAccel * dt, std::min(kAccel * dt, allowed - v_));
    double move = v_ * dt;
    while (move > 0) {
        const Vec3 d = legs_[i_] - *at_;
        const double n = d.norm();
        if (n > move) {
            dir_ = d / n;
            *at_ += dir_ * move;
            break;
        }
        at_ = legs_[i_];
        move -= n;
        if (on_last_leg()) {
            v_ = 0.0;
            break;
        }
        ++i_;
    }
    return *at_;
}

void SmoothReference::start(const std::vector<Pose>& legs,
                            const Pose& vehicle) {
    if (!started_) {
        started_ = true;
        p_ = vehicle.xyz();
        yaw_ = vehicle.yaw;
    }
    std::vector<Vec3> points;
    yaw_goals_.clear();
    for (const auto& q : legs) {
        points.push_back(q.xyz());
        yaw_goals_.push_back(q.yaw);
    }
    path_.start(points, p_);
}

void SmoothReference::stop() {
    if (started_) {
        path_.start({path_.stopping_point()}, p_);
        yaw_goals_ = {yaw_};
    }
}

void SmoothReference::step(double dt, const Vec3& vehicle) {
    const Vec3 goal = path_.step(dt, vehicle);
    const int n = std::max(1, static_cast<int>(std::ceil(dt / 0.02)));
    const double h = dt / n, w = kOmega;
    for (int k = 0; k < n; ++k) {
        const Vec3 jerk =
            w * w * w * (goal - p_) - 3 * w * w * vel_ - 3 * w * acc_;
        p_ += h * vel_;
        vel_ += h * acc_;
        acc_ += h * jerk;
        const double e = wrap(yaw_goals_[path_.index()] - yaw_);
        // as fast as still lets it brake for the goal
        const double want = std::copysign(
            std::min({kTurnRate, std::sqrt(2 * 0.7 * kTurnAccel * std::abs(e)),
                      2.0 * std::abs(e)}),
            e);
        yaw_vel_ +=
            std::clamp(want - yaw_vel_, -kTurnAccel * h, kTurnAccel * h);
        yaw_ = wrap(yaw_ + h * yaw_vel_);
    }
}

}  // namespace vortex::autonomy
