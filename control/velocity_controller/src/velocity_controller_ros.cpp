#include "velocity_controller/velocity_controller_ros.hpp"
#include <Eigen/src/Core/DiagonalMatrix.h>
#include <rmw/types.h>
#include <Eigen/Dense>
#include <chrono>
#include <cmath>
#include <lifecycle_msgs/msg/detail/transition__struct.hpp>
#include <numbers>
#include <rclcpp/parameter_value.hpp>
#include <rclcpp/utilities.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>
#include <vector>
#include "vortex_msgs/msg/los_guidance.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "velocity_controller/control_manager.hpp"
#include "velocity_controller/lib/controller.hpp"
#include "velocity_controller/utilities.hpp"
#include "velocity_controller/lib/3DOF_PID.hpp"
#include "spdlog/spdlog.h"
#include "Eigen/Dense"
#include "thrust_allocator_auv/thrust_allocator_utils.hpp"

namespace {

/** @brief Declares a parameter that must be set in the config files and returns its value.
    @throws rclcpp::exceptions::InvalidParameterTypeException with the parameter name if it is missing or has the wrong type
*/
template <typename T>
T declare_required_parameter(rclcpp_lifecycle::LifecycleNode& node, const std::string& name) {
    try {
        return node.declare_parameter<T>(name);
    } catch (const rclcpp::ParameterTypeException& e) {
        // The rclcpp message for a missing parameter does not include the name
        throw rclcpp::exceptions::InvalidParameterTypeException(name, e.what());
    }
}

}  // namespace

auto start_message{R"(
 __     __   _             _   _             ____             _              _  _            
 \ \   / /__| | ___   ___ (_) | |_ _   _    / ___|___  _ __  | |_ _ __ ___  | || |  ___ _ __ 
  \ \ / / _ \ |/ _ \ / __|| | | __| | | |  | |   / _ \| '_ \ | __| '__/ _ \ | || | / _ \ '__|
   \ V /  __/ | (_) | (__ | | | |_| |_| |  | |__| (_) | | | \| |_| | | (_) || || ||  __/ |   
    \_/ \___|_|\___/ \___||_|  \__|\__, |   \____\___/|_| |_| \__|_|  \___/ |_||_| \___|_|   
                                    |___/                           Henrik Mæland Haakenaasen
)"};

Velocity_node::Velocity_node(const rclcpp::NodeOptions& options)
    : rclcpp_lifecycle::LifecycleNode("velocity_controller_lifecycle", options),
      pub_QoS(10),
      sub_QoS(10) {
    get_new_parameters();
    initialize_controllers();
    pub_QoS.keep_last(10)
        .reliability(RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT)
        .durability(RMW_QOS_POLICY_DURABILITY_VOLATILE);
    sub_QoS.keep_last(10)
        .reliability(RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT)
        .durability(RMW_QOS_POLICY_DURABILITY_VOLATILE);

    // Automatically start in activate if auto_start is true
    if (node_settings.auto_start) {
        startup_timer_ =
            create_wall_timer(std::chrono::milliseconds(0), [this]() {
                startup_timer_->cancel();
                trigger_transition(
                    lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);
            });
    }
    spdlog::info(start_message);
    return;
}
//TODO(henrimha): Split the ROS part and the c++ part into seperate files/classes
void Velocity_node::publish_thrust() {
    if (node_settings.odometry_dropout_guard) {
        publish_counter++;
        if (publish_counter >= 100) {
            control_manager_ptr->reset_controllers();
            RCLCPP_WARN(this->get_logger(), "Odometry dropout, no thrust");
            return;
        }
    }
    thrust_out = control_manager_ptr->get_output(guidance_values, current_state);
    /*geometry_msgs::msg::WrenchStamped test;
    test.wrench.force.set__y(25);*/
    publisher_thrust->publish(thrust_out);
    return;
}

// Callback functions
void Velocity_node::guidance_callback(
    const vortex_msgs::msg::LOSGuidance::SharedPtr msg_ptr) {
    if (node_settings.reset_on_new_ref) {  // On big step changes, reset the controllers to
                             // avoid big overshoots
        if (abs(msg_ptr->surge - guidance_values.surge) >= 0.1)
            control_manager_ptr->reset_controller(1);
        if (abs(msg_ptr->pitch - guidance_values.pitch) > std::numbers::pi / 4)
            control_manager_ptr->reset_controller(2);
        if (abs(msg_ptr->yaw - guidance_values.yaw) > std::numbers::pi / 4)
            control_manager_ptr->reset_controller(3);
    }
    guidance_values = msg_ptr;  // overloaded to fix all the internal states

    return;
}

void Velocity_node::odometry_callback(
    const nav_msgs::msg::Odometry::SharedPtr msg_ptr) {
    publish_counter = 0;
    current_state = msg_ptr;  // overloaded to fix all the internal states
    return;
}

void Velocity_node::get_new_parameters() {
    // topics
    node_settings.topic_thrust = declare_required_parameter<std::string>(*this, "topics.wrench_input");
    node_settings.topic_guidance = declare_required_parameter<std::string>(*this, "topics.guidance.los");
    node_settings.topic_odometry = declare_required_parameter<std::string>(*this, "topics.odom");
    
    // Control manager settings
    declare_required_parameter<int>(*this, "Control_manager_settings.publish_rate");
    declare_required_parameter<int>(*this, "Control_manager_settings.controller_type");
    this->declare_parameter<bool>("Control_manager_settings.anti_overshoot", true);

    //Node settings
    this->declare_parameter<bool>("Node_settings.auto_start", false);
    this->declare_parameter<bool>("Node_settings.reset_on_new_ref", true);
    this->declare_parameter<bool>("Node_settings.odometry_dropout_guard", true);
    
    // PID Params
    declare_required_parameter<std::vector<double>>(*this, "3DOF_PID_params.surge");
    declare_required_parameter<std::vector<double>>(*this, "3DOF_PID_params.pitch");
    declare_required_parameter<std::vector<double>>(*this, "3DOF_PID_params.yaw");

    // LQR Parameters
    declare_required_parameter<std::vector<double>>(*this, "LQR_params.Q");
    declare_required_parameter<std::vector<double>>(*this, "LQR_params.R");
    declare_required_parameter<std::vector<double>>(*this, "physical.mass_matrix");

    // D
    declare_required_parameter<std::vector<double>>(*this, "dampening_matrix_low");
    declare_required_parameter<std::vector<double>>(*this, "dampening_matrix_high");
    
}
void Velocity_node::initialize_controllers() {
    //TODO(henrimha): parameter validation or in control manager
    //Initialize Node
    node_settings.auto_start = this->get_parameter("Node_settings.auto_start").as_bool();
    node_settings.reset_on_new_ref = this->get_parameter("Node_settings.reset_on_new_ref").as_bool();
    node_settings.publish_rate = this->get_parameter("Control_manager_settings.publish_rate").as_int();
    node_settings.odometry_dropout_guard = this->get_parameter("Node_settings.odometry_dropout_guard").as_bool();


    //Initialize control manager parameters
    controller_params control_params;
    control_params.num_dimensions =
        declare_required_parameter<int>(*this, "propulsion.dimensions.num");
    control_params.num_thrusters =
        declare_required_parameter<int>(*this, "propulsion.thrusters.num");
    Eigen::MatrixXd thruster_position_ = double_array_to_eigen_matrix(
        declare_required_parameter<std::vector<double>>(*this, "propulsion.thrusters.thruster_position"),
        control_params.num_dimensions, control_params.num_thrusters);
    Eigen::MatrixXd thruster_force_direction_ = double_array_to_eigen_matrix(
        declare_required_parameter<std::vector<double>>(*this, "propulsion.thrusters.thruster_force_direction"),
        control_params.num_dimensions, control_params.num_thrusters);
    Eigen::Vector3d center_of_mass_ = double_array_to_eigen_vector3d(
        declare_required_parameter<std::vector<double>>(*this, "physical.center_of_mass"));
    Eigen::MatrixXd thrust_configuration_ =  vortex::utils::math::build_thrust_configuration_matrix(
            thruster_force_direction_, thruster_position_, center_of_mass_);
    control_params.thruster_position = thruster_position_;
    control_params.thruster_force_direction = thruster_force_direction_;
    control_params.center_of_mass = center_of_mass_;
    control_params.min_thrust =
        declare_required_parameter<double>(*this, "propulsion.thrusters.constraints.min_force");
    control_params.max_thrust =
        declare_required_parameter<double>(*this, "propulsion.thrusters.constraints.max_force");
    
    auto control_type = this->get_parameter("Control_manager_settings.controller_type").as_int();
    auto anti_overshoot = this->get_parameter("Control_manager_settings.anti_overshoot").as_bool();
    control_manager_params control_manager_params(control_type, anti_overshoot, 1);
    control_manager_params.control_params = control_params;


    //Some general parameters
    double dt = node_settings.publish_rate / 1000.0;  // Convert ms to seconds
    
    // Initialize 3DOF_PID params
    auto surge_gains = this->get_parameter("3DOF_PID_params.surge").as_double_array();
    auto pitch_gains = this->get_parameter("3DOF_PID_params.pitch").as_double_array();
    auto yaw_gains = this->get_parameter("3DOF_PID_params.yaw").as_double_array();
    PID_3DOF_params pid_3dof_params(surge_gains, pitch_gains, yaw_gains, dt);

    //Initialize LQR controller params
    Eigen::Matrix<double,8,8> Q;
    Q.setZero();
    std::vector<double> Q_vec = this->get_parameter("LQR_params.Q").as_double_array();
    Q.diagonal()=Eigen::Map<Eigen::VectorXd>(Q_vec.data(), 8);
    std::vector<double> R_vec = this->get_parameter("LQR_params.R").as_double_array();
    Eigen::Matrix<double,3,3> R;
    R.setZero();
    R.diagonal()=Eigen::Map<Eigen::VectorXd>(R_vec.data(), 3);
    Eigen::Matrix<double,6,6> inertia_matrix = double_array_to_eigen_matrix(this->get_parameter("physical.mass_matrix").as_double_array(),6,6);
    Eigen::Matrix<double,6,6> D_low = double_array_to_eigen_matrix(this->get_parameter("dampening_matrix_low").as_double_array(),6,6);
    Eigen::Matrix<double,6,6> D_high = double_array_to_eigen_matrix(this->get_parameter("dampening_matrix_high").as_double_array(),6,6);
    LQR_params lqr_params(Q, R, inertia_matrix, D_low, D_high, dt);
    
    //Initalize all the controllers in control manager
    control_manager_ptr = std::make_unique<control_manager>(control_manager_params);
    control_manager_ptr->initialize_3DOF_controller(pid_3dof_params);
    control_manager_ptr->initialize_LQR_controller(lqr_params);
    return;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
Velocity_node::on_configure(const rclcpp_lifecycle::State&) {
    RCLCPP_INFO(get_logger(), "Configure VC");

    // Publishers
    publisher_thrust = create_publisher<geometry_msgs::msg::WrenchStamped>(
        node_settings.topic_thrust, pub_QoS);

    // Subscribers
    subscriber_Odometry = this->create_subscription<nav_msgs::msg::Odometry>(
        node_settings.topic_odometry, sub_QoS,
        std::bind(&Velocity_node::odometry_callback, this,
                  std::placeholders::_1));
    subscriber_guidance =
        this->create_subscription<vortex_msgs::msg::LOSGuidance>(
            node_settings.topic_guidance, sub_QoS,
            std::bind(&Velocity_node::guidance_callback, this,
                      std::placeholders::_1));
    // Timer
    if (first_start && node_settings.auto_start) {
        startup_timer_ =
            create_wall_timer(std::chrono::milliseconds(0), [this]() {
                startup_timer_->cancel();
                trigger_transition(
                    lifecycle_msgs::msg::Transition::TRANSITION_ACTIVATE);
            });
    }
    first_start = false;
    return CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
Velocity_node::on_activate(const rclcpp_lifecycle::State& state) {
    RCLCPP_INFO(get_logger(), "Activating...");
    timer_calculation =
        this->create_wall_timer(std::chrono::milliseconds(node_settings.publish_rate),
                                std::bind(&Velocity_node::publish_thrust, this));
    auto ret = LifecycleNode::on_activate(state);

    return ret;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
Velocity_node::on_deactivate(const rclcpp_lifecycle::State& state) {
    RCLCPP_INFO(get_logger(), "Deactivating...");
    auto ret = LifecycleNode::on_deactivate(state);
    timer_calculation.reset();
    control_manager_ptr->reset_controllers();
    return ret;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
Velocity_node::on_cleanup(const rclcpp_lifecycle::State&) {
    RCLCPP_INFO(get_logger(), "Cleaning up...");
    timer_calculation.reset();
    publisher_thrust.reset();
    subscriber_guidance.reset();
    subscriber_Odometry.reset();
    return CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
Velocity_node::on_shutdown(const rclcpp_lifecycle::State& state) {
    RCLCPP_INFO(get_logger(), "Shutting down from state %s",
                state.label().c_str());
    if (timer_calculation)
        timer_calculation->cancel();
    timer_calculation.reset();
    publisher_thrust.reset();
    subscriber_guidance.reset();
    subscriber_Odometry.reset();
    should_exit_ = true;
    return CallbackReturn::SUCCESS;
}

RCLCPP_COMPONENTS_REGISTER_NODE(Velocity_node)


