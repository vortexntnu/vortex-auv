#ifndef VERTICAL_HOLD__VERTICAL_HOLD_HPP_
#define VERTICAL_HOLD__VERTICAL_HOLD_HPP_

#include <cstdint>
#include <optional>
#include <string>

namespace vortex::guidance {

/**
 * @brief What the vertical hold keeps constant. Values match the constants in
 * vortex_msgs/msg/VerticalHold.
 */
enum class HoldType : uint8_t { off = 0, depth = 1, altitude = 2 };

/**
 * @brief Current hold, as published on the state topic.
 *
 * setpoint is z [m] in the odom frame (positive down) for depth, and the
 * distance above the seabed [m] for altitude. Unused when type is off.
 */
struct HoldState {
    HoldType type{HoldType::off};
    double setpoint{0.0};
};

/**
 * @brief Keeps the vertical hold state and turns it into a z reference.
 *
 * Independent of the operation mode: the hold can be on in manual, reference
 * or autonomous. Has no ROS dependencies, so it can be unit tested.
 */
class VerticalHold {
   public:
    /**
     * @param max_adjust_step Largest setpoint change [m] accepted from a
     * single adjust() call; larger steps are clamped.
     */
    explicit VerticalHold(double max_adjust_step);

    /**
     * @brief Request a new hold.
     * @param type The hold to switch to.
     * @param capture_current Hold the current depth instead of setpoint.
     * @param setpoint Used when capture_current is false.
     * @param current_z The latest z [m], or nullopt if no fresh pose.
     * @return nullopt on success, else why the request was rejected. A
     * rejected request leaves the state unchanged.
     */
    std::optional<std::string> request(HoldType type,
                                       bool capture_current,
                                       double setpoint,
                                       std::optional<double> current_z);

    /** @brief Turn the hold off. */
    void turn_off();

    /**
     * @brief Move the setpoint, e.g. from the pilot's heave input.
     * @param dz Change in z [m], positive down. Ignored when the hold is off
     * or dz is not finite.
     */
    void adjust(double dz);

    /** @brief The z reference [m] to hold, or nullopt when the hold is off. */
    std::optional<double> z_ref() const;

    HoldState state() const { return state_; }

    bool active() const { return state_.type != HoldType::off; }

   private:
    double max_adjust_step_;
    HoldState state_{};
};

}  // namespace vortex::guidance

#endif  // VERTICAL_HOLD__VERTICAL_HOLD_HPP_
