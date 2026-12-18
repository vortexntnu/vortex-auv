#include "vertical_hold/vertical_hold.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace vortex::guidance {

VerticalHold::VerticalHold(double max_adjust_step)
    : max_adjust_step_(max_adjust_step) {
    if (!std::isfinite(max_adjust_step_) || max_adjust_step_ <= 0.0) {
        throw std::invalid_argument("max_adjust_step must be > 0");
    }
}

std::optional<std::string> VerticalHold::request(
    HoldType type,
    bool capture_current,
    double setpoint,
    std::optional<double> current_z) {
    switch (type) {
        case HoldType::off:
            turn_off();
            return std::nullopt;

        case HoldType::depth: {
            double z = setpoint;
            if (capture_current) {
                if (!current_z || !std::isfinite(*current_z)) {
                    return "no fresh pose, cannot capture the current depth";
                }
                z = *current_z;
            } else if (!std::isfinite(setpoint)) {
                return "setpoint must be a finite number";
            }
            state_ = HoldState{HoldType::depth, z};
            return std::nullopt;
        }

        case HoldType::altitude:
            return "altitude hold is not implemented yet";
    }
    return "unknown hold type";
}

void VerticalHold::turn_off() {
    state_ = HoldState{};
}

void VerticalHold::adjust(double dz) {
    if (!active() || !std::isfinite(dz)) {
        return;
    }
    dz = std::clamp(dz, -max_adjust_step_, max_adjust_step_);
    if (state_.type == HoldType::depth) {
        state_.setpoint += dz;
    }
}

std::optional<double> VerticalHold::z_ref() const {
    if (state_.type == HoldType::depth) {
        return state_.setpoint;
    }
    return std::nullopt;
}

}  // namespace vortex::guidance
