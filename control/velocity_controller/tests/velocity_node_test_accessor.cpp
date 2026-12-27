#include <gtest/gtest.h>
#include <algorithm>
#include <lifecycle_msgs/msg/state.hpp>
#include <memory>
#include <string>
#include <vector>
#include "velocity_controller/velocity_controller_ros.hpp"
#include "velocity_controller/tests/velocity_node_test_accessor.hpp"

namespace {

std::vector<rclcpp::Parameter> make_full_parameter_overrides() {
    return {
        // topics
        rclcpp::Parameter("topics.wrench_input", "thrust_out"),
        rclcpp::Parameter("topics.guidance.los", "guidance/los"),
        rclcpp::Parameter("topics.odom", "odom"),

        // Control_manager_settings
        rclcpp::Parameter("Control_manager_settings.publish_rate", 100),
        rclcpp::Parameter("Control_manager_settings.controller_type", 1),
        rclcpp::Parameter("Control_manager_settings.anti_overshoot", false),

        // Node_settings
        rclcpp::Parameter("Node_settings.auto_start", false),  // false i tester - unngå auto-transisjon
        rclcpp::Parameter("Node_settings.reset_on_new_ref", true),
        rclcpp::Parameter("Node_settings.odometry_dropout_guard", true),

        // 3DOF_PID_params
        rclcpp::Parameter("3DOF_PID_params.surge", std::vector<double>{500.0, 50.0, 5.0}),
        rclcpp::Parameter("3DOF_PID_params.pitch", std::vector<double>{60.0, 8.0, 12.0}),
        rclcpp::Parameter("3DOF_PID_params.yaw", std::vector<double>{10.0, 1.0, 5.0}),

        // LQR_params
        rclcpp::Parameter("LQR_params.Q", std::vector<double>{200.0,32.84,32.84,15.0,15.0,100.0,32.84,32.84}),
        rclcpp::Parameter("LQR_params.R", std::vector<double>{0.02, 3.1, 3.10}),
        rclcpp::Parameter("physical.mass_matrix", std::vector<double>{
            53.7,0,0,0,0,0, 0,53.7,0,0,0,0, 0,0,53.7,0,0,0,
            0,0,0,11.0628,1.086,-3.17502, 0,0,0,1.086,23.1128,0.1025,
            0,0,0,-3.17502,0.1025,26.23998}),

        rclcpp::Parameter("dampening_matrix_low", std::vector<double>{
            104.0,0,0,0,0,0, 0,46,0,0,0,0, 0,0,46,0,0,0,
            0,0,0,46,0,0, 0,0,0,0,46,0, 0,0,0,0,0,46}),
        rclcpp::Parameter("dampening_matrix_high", std::vector<double>{
            1,0,0,0,0,0, 0,1,0,0,0,0, 0,0,1,0,0,0,
            0,0,0,1,0,0, 0,0,0,0,1,0, 0,0,0,0,0,1}),

        // propulsion / physical (fra thruster-fixturen vi allerede har brukt)
        rclcpp::Parameter("propulsion.dimensions.num", 3),
        rclcpp::Parameter("propulsion.thrusters.num", 8),
        rclcpp::Parameter("propulsion.thrusters.thruster_position", std::vector<double>{
            0.413892, 0.140095, -0.163904, -0.413892, -0.413892, -0.163904, 0.140095, 0.413892,
            0.313022, 0.313022,  0.313022,  0.313022, -0.313022, -0.313022, -0.313022, -0.313022,
            0.021736, 0.021736,  0.021736,  0.021736,  0.021736,  0.021736,  0.021736,  0.021736}),
        rclcpp::Parameter("propulsion.thrusters.thruster_force_direction", std::vector<double>{
            0.70711, 0.00000, 0.00000, -0.70711, -0.70711, 0.00000, 0.00000, 0.70711,
           -0.70711, 0.00000, 0.00000, -0.70711,  0.70711, 0.00000, 0.00000, 0.70711,
            0.00000, 1.00000, 1.00000,  0.00000,  0.00000, 1.00000, 1.00000, 0.00000}),
        rclcpp::Parameter("physical.center_of_mass", std::vector<double>{0.0, 0.0, 0.01}),
        rclcpp::Parameter("propulsion.thrusters.constraints.min_force", -40.0),
        rclcpp::Parameter("propulsion.thrusters.constraints.max_force", 40.0),
    };
}

rclcpp::NodeOptions make_node_options(std::vector<rclcpp::Parameter> overrides) {
    rclcpp::NodeOptions options;
    options.parameter_overrides(overrides);
    return options;
}

}  // namespace

class RclcppEnvironment : public ::testing::Environment {
public:
    void SetUp() override { rclcpp::init(0, nullptr); }
    void TearDown() override { rclcpp::shutdown(); }
};

// Registrer én gang, brukes av alle testfiler som lenkes inn i samme binary
::testing::Environment* const rclcpp_env =
    ::testing::AddGlobalTestEnvironment(new RclcppEnvironment);

// ---------- Parameter-lasting ----------

TEST(VelocityNodeParameterTest, MissingRequiredParameterIsNamedInError) {
    const std::vector<std::string> optional = {
        "Control_manager_settings.anti_overshoot", "Node_settings.auto_start",
        "Node_settings.reset_on_new_ref", "Node_settings.odometry_dropout_guard"};

    const auto all = make_full_parameter_overrides();
    for (const auto& removed : all) {
        const std::string name = removed.get_name();
        if (std::find(optional.begin(), optional.end(), name) != optional.end()) {
            continue;
        }
        SCOPED_TRACE(name);
        auto overrides = all;
        overrides.erase(std::remove_if(overrides.begin(), overrides.end(),
            [&name](const rclcpp::Parameter& p) { return p.get_name() == name; }), overrides.end());
        try {
            Velocity_node node(make_node_options(overrides));
            ADD_FAILURE() << "The node started without a required parameter";
        } catch (const rclcpp::exceptions::InvalidParameterTypeException& e) {
            EXPECT_NE(std::string(e.what()).find("'" + name + "'"), std::string::npos) << e.what();
        }
    }
}

TEST(VelocityNodeParameterTest, CompleteValidParametersConstructWithoutThrowing) {
    EXPECT_NO_THROW({
        Velocity_node node(make_node_options(make_full_parameter_overrides()));
    });
}

TEST(VelocityNodeParameterTest, ControlManagerInitializedAfterConstruction) {
    Velocity_node node(make_node_options(make_full_parameter_overrides()));
    EXPECT_NE(VelocityNodeTestAccessor::get_control_manager(node), nullptr);
}

// ---------- Lifecycle-overganger ----------

class VelocityNodeLifecycleTest : public ::testing::Test {
protected:
    std::vector<rclcpp::Parameter> overrides = make_full_parameter_overrides();
    // auto_start=false i overrides - vi styrer overgangene manuelt i testene
    Velocity_node node{make_node_options(overrides)};
};

TEST_F(VelocityNodeLifecycleTest, ConfigureSucceeds) {
    auto result = node.configure();
    EXPECT_EQ(result.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
}

TEST_F(VelocityNodeLifecycleTest, ActivateAfterConfigureSucceeds) {
    node.configure();
    auto result = node.activate();
    EXPECT_EQ(result.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
}

TEST_F(VelocityNodeLifecycleTest, DeactivateAfterActivateSucceeds) {
    node.configure();
    node.activate();
    auto result = node.deactivate();
    EXPECT_EQ(result.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
}

TEST_F(VelocityNodeLifecycleTest, CleanupAfterDeactivateSucceeds) {
    node.configure();
    node.activate();
    node.deactivate();
    auto result = node.cleanup();
    EXPECT_EQ(result.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(VelocityNodeLifecycleTest, ShutdownFromUnconfiguredSucceeds) {
    auto result = node.shutdown();
    EXPECT_EQ(result.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);
}

// ---------- guidance_callback ----------

class VelocityNodeGuidanceCallbackTest : public ::testing::Test {
protected:
    Velocity_node node{make_node_options(make_full_parameter_overrides())};
};

TEST_F(VelocityNodeGuidanceCallbackTest, GuidanceValuesUpdateCorrectly) {
    auto msg = std::make_shared<vortex_msgs::msg::LOSGuidance>();
    msg->surge = 1.5;
    msg->pitch = 0.3;
    msg->yaw = 0.7;

    VelocityNodeTestAccessor::guidance_callback(node, msg);

    const auto& guidance = VelocityNodeTestAccessor::get_guidance_values(node);
    EXPECT_DOUBLE_EQ(guidance.surge, 1.5);
    EXPECT_DOUBLE_EQ(guidance.pitch, 0.3);
    EXPECT_DOUBLE_EQ(guidance.yaw, 0.7);
}

// ---------- guidance_callback: controller reset on large reference steps ----------

enum class Axis { surge, pitch, yaw };

struct ReferenceStepCase {
    const char* name;
    Axis axis;
    double step;
    bool reset_on_new_ref;
    bool expect_reset;
};

class VelocityNodeReferenceStepTest : public ::testing::TestWithParam<ReferenceStepCase> {
protected:
    static constexpr double kError = 0.05;

    // Runs one control step where the reference is kError above the state, so
    // the error is the same before and after a reference step. The only thing
    // that can then lower the output is a controller reset.
    static double run_step(Velocity_node& node, Axis axis, double reference) {
        auto guidance = std::make_shared<vortex_msgs::msg::LOSGuidance>();
        auto odom = std::make_shared<nav_msgs::msg::Odometry>();
        const double measured = reference - kError;
        double pitch = 0.0, yaw = 0.0;
        switch (axis) {
            case Axis::surge:
                guidance->surge = reference;
                odom->twist.twist.linear.x = measured;
                break;
            case Axis::pitch:
                guidance->pitch = reference;
                pitch = measured;
                break;
            case Axis::yaw:
                guidance->yaw = reference;
                yaw = measured;
                break;
        }
        odom->pose.pose.orientation = euler_angle_to_quaternion(0.0, pitch, yaw);
        VelocityNodeTestAccessor::odometry_callback(node, odom);
        VelocityNodeTestAccessor::guidance_callback(node, guidance);
        VelocityNodeTestAccessor::publish_thrust(node);

        const auto& wrench = VelocityNodeTestAccessor::get_thrust_out(node).wrench;
        switch (axis) {
            case Axis::surge: return wrench.force.x;
            case Axis::pitch: return wrench.torque.y;
            default: return wrench.torque.z;
        }
    }
};

TEST_P(VelocityNodeReferenceStepTest, ResetsOnlyOnLargeSteps) {
    const auto& c = GetParam();
    auto overrides = make_full_parameter_overrides();
    for (auto& p : overrides) {
        if (p.get_name() == "Node_settings.reset_on_new_ref") {
            p = rclcpp::Parameter(p.get_name(), c.reset_on_new_ref);
        }
    }
    Velocity_node node{make_node_options(overrides)};
    node.configure();
    node.activate();

    const double first = run_step(node, c.axis, 0.0);
    double before = first;
    for (int i = 0; i < 10; i++) {
        before = run_step(node, c.axis, 0.0);
    }
    const double after = run_step(node, c.axis, c.step);

    ASSERT_GT(first, 0.0);
    if (c.expect_reset) {
        EXPECT_NEAR(after, first, 1e-6);  // same output as a newly started controller
    } else {
        EXPECT_GT(after, before);  // the integral keeps growing
    }
}

// The limits are 0.1 for surge and pi/4 (0.785) for pitch and yaw
INSTANTIATE_TEST_SUITE_P(
    Thresholds, VelocityNodeReferenceStepTest,
    ::testing::Values(
        ReferenceStepCase{"SurgeBelowLimit", Axis::surge, 0.09, true, false},
        ReferenceStepCase{"SurgeAboveLimit", Axis::surge, 0.11, true, true},
        ReferenceStepCase{"SurgeNegativeStep", Axis::surge, -0.11, true, true},
        ReferenceStepCase{"PitchBelowLimit", Axis::pitch, 0.75, true, false},
        ReferenceStepCase{"PitchAboveLimit", Axis::pitch, 0.82, true, true},
        ReferenceStepCase{"YawBelowLimit", Axis::yaw, 0.75, true, false},
        ReferenceStepCase{"YawAboveLimit", Axis::yaw, 0.82, true, true},
        ReferenceStepCase{"SurgeResetDisabled", Axis::surge, 0.5, false, false}),
    [](const auto& info) { return std::string(info.param.name); });

// ---------- odometry_callback ----------

TEST_F(VelocityNodeGuidanceCallbackTest, OdometryCallbackResetsPublishCounter) {
    node.configure();
    node.activate();
    for (int i = 0; i < 5; ++i) {
        VelocityNodeTestAccessor::publish_thrust(node);
    }
    ASSERT_EQ(VelocityNodeTestAccessor::get_publish_counter(node), 5);

    VelocityNodeTestAccessor::odometry_callback(node, std::make_shared<nav_msgs::msg::Odometry>());
    EXPECT_EQ(VelocityNodeTestAccessor::get_publish_counter(node), 0);
}

// ---------- publish_thrust: odometry dropout guard ----------

TEST_F(VelocityNodeGuidanceCallbackTest, DropoutGuardTriggersAfter100CallsWithoutOdometry) {
    // The publisher only exists after configure. The node is never spun, so
    // the control timer does not add extra calls to publish_thrust().
    node.configure();
    node.activate();

    // Zero reference and zero state give zero thrust
    for (int i = 0; i < 99; ++i) {
        VelocityNodeTestAccessor::publish_thrust(node);
    }
    const auto& thrust = VelocityNodeTestAccessor::get_thrust_out(node);
    ASSERT_DOUBLE_EQ(thrust.wrench.force.x, 0.0);

    // From call 100 the guard returns early, so a new reference has no effect
    auto guidance = std::make_shared<vortex_msgs::msg::LOSGuidance>();
    guidance->surge = 0.5;
    VelocityNodeTestAccessor::guidance_callback(node, guidance);
    for (int i = 0; i < 50; ++i) {
        VelocityNodeTestAccessor::publish_thrust(node);
    }
    EXPECT_DOUBLE_EQ(thrust.wrench.force.x, 0.0);

    // New odometry clears the guard and thrust is calculated again
    auto odom = std::make_shared<nav_msgs::msg::Odometry>();
    odom->pose.pose.orientation.w = 1.0;
    VelocityNodeTestAccessor::odometry_callback(node, odom);
    VelocityNodeTestAccessor::publish_thrust(node);
    EXPECT_GT(thrust.wrench.force.x, 0.0);
}
