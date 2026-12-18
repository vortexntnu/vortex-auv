#include "vertical_hold/vertical_hold_ros.hpp"
#include <spdlog/spdlog.h>
#include <chrono>
#include <rclcpp_components/register_node_macro.hpp>
#include <string>
#include <vortex/utils/ros/qos_profiles.hpp>

namespace vortex::guidance {

namespace {

std::string hold_type_to_string(HoldType type) {
    switch (type) {
        case HoldType::off:
            return "off";
        case HoldType::depth:
            return "depth";
        case HoldType::altitude:
            return "altitude";
    }
    return "unknown";
}

}  // namespace

VerticalHoldNode::VerticalHoldNode(const rclcpp::NodeOptions& options)
    : Node("vertical_hold_node", options),
      hold_(this->declare_parameter<double>("max_adjust_step", 0.05)) {
    pose_timeout_s_ = this->declare_parameter<double>("pose_timeout_s", 0.5);
    setup_interfaces();
    publish_state();
    spdlog::info("Vertical hold node started, hold is off");
}

void VerticalHoldNode::setup_interfaces() {
    const auto qos_sensor_data =
        vortex::utils::qos_profiles::sensor_data_profile(1);
    const auto qos_reliable = vortex::utils::qos_profiles::reliable_profile(1);

    const auto pose_topic = this->declare_parameter<std::string>("topics.pose");
    const auto killswitch_topic =
        this->declare_parameter<std::string>("topics.killswitch");
    const auto state_topic =
        this->declare_parameter<std::string>("topics.vertical_hold.state");
    const auto z_ref_topic =
        this->declare_parameter<std::string>("topics.vertical_hold.z_ref");
    const auto adjust_topic =
        this->declare_parameter<std::string>("topics.vertical_hold.adjust");
    const auto service_name =
        this->declare_parameter<std::string>("services.set_vertical_hold");
    const int publish_rate_ms =
        this->declare_parameter<int>("publish_rate_ms", 20);

    pose_sub_ = this->create_subscription<
        geometry_msgs::msg::PoseWithCovarianceStamped>(
        pose_topic, qos_sensor_data,
        [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr
                   msg) {
            last_z_ = msg->pose.pose.position.z;
            last_pose_time_ = this->now();
        });

    killswitch_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        killswitch_topic, qos_reliable,
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
            if (msg->data && hold_.active()) {
                hold_.turn_off();
                publish_state();
                spdlog::info("Vertical hold turned off by the killswitch");
            }
        });

    adjust_sub_ = this->create_subscription<std_msgs::msg::Float64>(
        adjust_topic, qos_sensor_data,
        [this](const std_msgs::msg::Float64::SharedPtr msg) {
            if (!hold_.active()) {
                return;
            }
            hold_.adjust(msg->data);
            publish_state();
        });

    state_pub_ = this->create_publisher<vortex_msgs::msg::VerticalHold>(
        state_topic,
        vortex::utils::qos_profiles::reliable_transient_local_profile(1));

    z_ref_pub_ = this->create_publisher<std_msgs::msg::Float64>(z_ref_topic,
                                                                qos_reliable);

    set_vertical_hold_service_ =
        this->create_service<vortex_msgs::srv::SetVerticalHold>(
            service_name,
            [this](const std::shared_ptr<
                       vortex_msgs::srv::SetVerticalHold::Request> request,
                   std::shared_ptr<vortex_msgs::srv::SetVerticalHold::Response>
                       response) {
                set_vertical_hold_callback(request, response);
            });

    z_ref_timer_ =
        this->create_wall_timer(std::chrono::milliseconds(publish_rate_ms),
                                [this]() { publish_z_ref(); });
}

void VerticalHoldNode::set_vertical_hold_callback(
    const std::shared_ptr<vortex_msgs::srv::SetVerticalHold::Request> request,
    std::shared_ptr<vortex_msgs::srv::SetVerticalHold::Response> response) {
    const auto requested_type = request->requested_vertical_hold.hold_type;
    if (requested_type > vortex_msgs::msg::VerticalHold::ALTITUDE) {
        response->success = false;
        response->message =
            "unknown hold type " + std::to_string(requested_type);
    } else {
        const auto error = hold_.request(
            static_cast<HoldType>(requested_type), request->capture_current,
            request->requested_vertical_hold.setpoint, fresh_z());
        response->success = !error.has_value();
        response->message = error.value_or("");
    }

    if (response->success) {
        publish_state();
        spdlog::info("Vertical hold set to {} (setpoint {:.3f})",
                     hold_type_to_string(hold_.state().type),
                     hold_.state().setpoint);
    } else {
        spdlog::warn("Vertical hold request rejected: {}", response->message);
    }
    response->current_vertical_hold = state_to_ros();
}

std::optional<double> VerticalHoldNode::fresh_z() const {
    if (!last_z_) {
        return std::nullopt;
    }
    if ((this->now() - last_pose_time_).seconds() > pose_timeout_s_) {
        return std::nullopt;
    }
    return last_z_;
}

vortex_msgs::msg::VerticalHold VerticalHoldNode::state_to_ros() const {
    vortex_msgs::msg::VerticalHold msg;
    msg.hold_type = static_cast<uint8_t>(hold_.state().type);
    msg.setpoint = hold_.state().setpoint;
    return msg;
}

void VerticalHoldNode::publish_state() {
    state_pub_->publish(state_to_ros());
}

void VerticalHoldNode::publish_z_ref() {
    const auto z_ref = hold_.z_ref();
    if (!z_ref) {
        return;
    }
    std_msgs::msg::Float64 msg;
    msg.data = *z_ref;
    z_ref_pub_->publish(msg);
}

}  // namespace vortex::guidance

RCLCPP_COMPONENTS_REGISTER_NODE(vortex::guidance::VerticalHoldNode)
