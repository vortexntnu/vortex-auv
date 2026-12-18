#ifndef VERTICAL_HOLD__VERTICAL_HOLD_ROS_HPP_
#define VERTICAL_HOLD__VERTICAL_HOLD_ROS_HPP_

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <vortex_msgs/msg/vertical_hold.hpp>
#include <vortex_msgs/srv/set_vertical_hold.hpp>
#include "vertical_hold/vertical_hold.hpp"

namespace vortex::guidance {

/**
 * @brief Owns the vertical hold (off / depth / altitude).
 *
 * - Service set_vertical_hold turns the hold on or off.
 * - Publishes the hold state on change (transient local, so late joiners get
 *   it) and the z reference at a fixed rate while the hold is on.
 * - The adjust topic moves the setpoint (e.g. from the joystick heave).
 * - The killswitch turns the hold off. Operation mode changes do not.
 */
class VerticalHoldNode : public rclcpp::Node {
   public:
    explicit VerticalHoldNode(
        const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

   private:
    void setup_interfaces();

    void set_vertical_hold_callback(
        const std::shared_ptr<vortex_msgs::srv::SetVerticalHold::Request>
            request,
        std::shared_ptr<vortex_msgs::srv::SetVerticalHold::Response> response);

    /** @brief Latest z, or nullopt if no pose or it is too old. */
    std::optional<double> fresh_z() const;

    void publish_state();

    void publish_z_ref();

    vortex_msgs::msg::VerticalHold state_to_ros() const;

    VerticalHold hold_;

    double pose_timeout_s_{};
    std::optional<double> last_z_;
    rclcpp::Time last_pose_time_;

    rclcpp::Subscription<
        geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr killswitch_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr adjust_sub_;

    rclcpp::Publisher<vortex_msgs::msg::VerticalHold>::SharedPtr state_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr z_ref_pub_;

    rclcpp::Service<vortex_msgs::srv::SetVerticalHold>::SharedPtr
        set_vertical_hold_service_;

    rclcpp::TimerBase::SharedPtr z_ref_timer_;
};

}  // namespace vortex::guidance

#endif  // VERTICAL_HOLD__VERTICAL_HOLD_ROS_HPP_
