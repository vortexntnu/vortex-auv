#ifndef DP_ADAPT_BACKS_CONTROLLER_QUAT__DP_ADAPT_BACKS_CONTROLLER_ROS_HPP_
#define DP_ADAPT_BACKS_CONTROLLER_QUAT__DP_ADAPT_BACKS_CONTROLLER_ROS_HPP_

#include <chrono>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <string>
#include <vortex/utils/types.hpp>
#include <vortex_msgs/msg/operation_mode.hpp>
#include <vortex_msgs/msg/reference_filter.hpp>
#include <vortex_msgs/msg/reference_filter_quat.hpp>
#include <vortex_msgs/msg/vertical_hold.hpp>
#include <vortex_msgs/srv/get_operation_mode.hpp>
#include "dp_adapt_backs_controller_quat/dp_adapt_backs_controller.hpp"
#include "dp_adapt_backs_controller_quat/typedefs.hpp"
#include "typedefs.hpp"

namespace vortex::control {

/** @brief ROS 2 node wrapper for the DP Adaptive Backstepping controller. */
class DPAdaptBacksControllerNode : public rclcpp::Node {
   public:
    explicit DPAdaptBacksControllerNode(
        const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

   private:
    /** @brief Client for the GetOperationMode service. */
    rclcpp::Client<vortex_msgs::srv::GetOperationMode>::SharedPtr
        get_operation_mode_client_;

    /**
     * @brief Callback for the killswitch topic.
     * @param msg Bool message containing the killswitch status.
     */
    void killswitch_callback(const std_msgs::msg::Bool::SharedPtr msg);

    /**
     * @brief Callback for the operation mode topic.
     * @param msg OperationMode message containing the current software mode.
     */
    void operation_mode_callback(
        const vortex_msgs::msg::OperationMode::SharedPtr msg);

    /**
     * @brief Callback for the pose topic.
     * @param msg PoseWithCovarianceStamped message containing the AUV pose.
     */
    void pose_callback(
        const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);

    /**
     * @brief Callback for the twist topic.
     * @param msg TwistWithCovarianceStamped message containing the AUV
     * velocity.
     */
    void twist_callback(
        const geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr msg);

    /** @brief Timer callback that computes and publishes the control wrench. */
    void publish_tau();

    /** @brief Declare and load all adaptive controller parameters from ROS
     * params. */
    void set_adap_params();

    /** @brief Create all subscribers, publishers, and the timer. */
    void set_subscribers_and_publisher();

    /** @brief Query the GetOperationMode service to initialise the operation
     * mode. */
    void initialize_operation_mode();

    /**
     * @brief Callback for the guidance topic.
     * @param msg ReferenceFilterQuat message containing the desired pose and
     * velocity.
     */
    void guidance_callback(
        const vortex_msgs::msg::ReferenceFilterQuat::SharedPtr msg);

    /** @brief Subscribe to the vertical hold state and z reference. */
    void set_vertical_hold_subscribers();

    /**
     * @brief Desired pose for this control step: pose_d_, with z replaced
     * by the vertical hold z reference when the hold applies.
     */
    vortex::utils::types::Pose desired_pose_with_hold();

    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr killswitch_sub_{};

    rclcpp::Subscription<vortex_msgs::msg::OperationMode>::SharedPtr
        operation_mode_sub_{};

    rclcpp::Subscription<
        geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_{};

    rclcpp::Subscription<
        geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr twist_sub_{};

    rclcpp::Subscription<vortex_msgs::msg::ReferenceFilterQuat>::SharedPtr
        guidance_sub_{};

    rclcpp::Subscription<vortex_msgs::msg::VerticalHold>::SharedPtr
        vertical_hold_state_sub_{};

    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr
        vertical_hold_z_ref_sub_{};

    rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr tau_pub_{};

    rclcpp::TimerBase::SharedPtr tau_pub_timer_{};

    std::chrono::milliseconds time_step_ms{};

    vortex::utils::types::Pose pose_;

    vortex::utils::types::Pose pose_d_;

    vortex::utils::types::Twist twist_;

    std::unique_ptr<DPAdaptBacksController> dp_adapt_backs_controller_{};

    bool killswitch_on_{true};

    vortex::utils::types::Mode operation_mode_{
        vortex::utils::types::Mode::manual};

    bool vertical_hold_active_{false};

    std::optional<double> vertical_hold_z_ref_{};

    rclcpp::Time vertical_hold_z_ref_time_{};

    double vertical_hold_z_ref_timeout_s_{};
};

}  // namespace vortex::control

#endif  // DP_ADAPT_BACKS_CONTROLLER_QUAT__DP_ADAPT_BACKS_CONTROLLER_ROS_HPP_
