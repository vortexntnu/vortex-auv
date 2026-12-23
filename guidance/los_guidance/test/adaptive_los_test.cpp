#include "los_guidance/lib/adaptive_los.hpp"
#include <gtest/gtest.h>

namespace vortex::guidance::los {

class AdaptiveLosTest : public ::testing::Test {
   protected:
    AdaptiveLosTest() : los_{get_params()} {}

    AdaptiveLosParams get_params() {
        AdaptiveLosParams p;
        p.lookahead_distance_h = 0.9;
        p.lookahead_distance_v = 1.4;
        p.adaptation_gain_h = 0.03;
        p.adaptation_gain_v = 0.02;
        p.time_step_s = 0.01;
        return p;
    }

    AdaptiveLOSGuidance los_;
    const double tol = 1e-9;
};

// Test commanded angles when drone is to the right of the track
TEST_F(AdaptiveLosTest, T01_test_commanded_angles) {
    types::GuidanceInputs inputs;
    inputs.prev_point = types::Point{0.0, 0.0, 0.0};
    inputs.next_point = types::Point{1.0, 0.0, 0.0};
    inputs.current_position = types::Point{0.0, 0.5, 0.0};

    const types::GuidanceOutputs O = los_.calculate_outputs(inputs);

    // Heading cmd should be between -pi/2 and 0
    EXPECT_LT(O.psi_d, 0.0);
    EXPECT_GT(O.psi_d, -1.57);

    // Pitch cmd should be zero
    EXPECT_NEAR(O.theta_d, 0.0, tol);
}

// Test commanded angles when drone is to the left of the track
TEST_F(AdaptiveLosTest, T02_test_commanded_angles) {
    types::GuidanceInputs inputs;
    inputs.prev_point = types::Point{0.0, 0.0, 0.0};
    inputs.next_point = types::Point{1.0, 0.0, 0.0};
    inputs.current_position = types::Point{0.0, -0.5, 0.0};

    const types::GuidanceOutputs O = los_.calculate_outputs(inputs);

    // Heading cmd should be between 0 and pi/2
    EXPECT_GT(O.psi_d, 0.0);
    EXPECT_LT(O.psi_d, 1.57);
    // Pitch cmd should be zero
    EXPECT_NEAR(O.theta_d, 0.0, tol);
}

// Test commanded angles when drone is under the track
TEST_F(AdaptiveLosTest, T03_test_commanded_angles) {
    types::GuidanceInputs inputs;
    inputs.prev_point = types::Point{0.0, 0.0, 0.0};
    inputs.next_point = types::Point{1.0, 0.0, 0.0};
    inputs.current_position = types::Point{0.0, 0.0, 0.5};

    const types::GuidanceOutputs O = los_.calculate_outputs(inputs);

    // Heading cmd should be 0
    EXPECT_NEAR(O.psi_d, 0.0, tol);
    // Pitch cmd should be between 0 and pi/2
    EXPECT_GT(O.theta_d, 0.0);
    EXPECT_LT(O.theta_d, 1.57);
}

// Test commanded angles when drone is above the track
TEST_F(AdaptiveLosTest, T04_test_commanded_angles) {
    types::GuidanceInputs inputs;
    inputs.prev_point = types::Point{0.0, 0.0, 0.0};
    inputs.next_point = types::Point{1.0, 0.0, 0.0};
    inputs.current_position = types::Point{0.0, 0.0, -0.5};

    const types::GuidanceOutputs O = los_.calculate_outputs(inputs);

    // Heading cmd should be 0
    EXPECT_NEAR(O.psi_d, 0.0, tol);
    // Pitch cmd should be between -pi/2 and 0
    EXPECT_LT(O.theta_d, 0.0);
    EXPECT_GT(O.theta_d, -1.57);
}

// Test commanded angles when drone is above and to the right of the track

TEST_F(AdaptiveLosTest, T05_test_commanded_angles) {
    types::GuidanceInputs inputs;
    inputs.prev_point = types::Point{0.0, 0.0, 0.0};
    inputs.next_point = types::Point{1.0, 0.0, 0.0};
    inputs.current_position = types::Point{0.0, 0.5, -0.5};

    const types::GuidanceOutputs O = los_.calculate_outputs(inputs);

    // Heading cmd should be between -pi/2 and 0
    EXPECT_LT(O.psi_d, 0.0);
    EXPECT_GT(O.psi_d, -1.57);
    // Pitch cmd should be between -pi/2 and 0
    EXPECT_LT(O.theta_d, 0.0);
    EXPECT_GT(O.theta_d, -1.57);
}

TEST(AdaptiveLosBoundsTest, T06_vertical_estimate_is_bounded) {
    AdaptiveLosParams p;
    p.lookahead_distance_h = 0.9;
    p.lookahead_distance_v = 1.4;
    p.adaptation_gain_h = 10.0;
    p.adaptation_gain_v = 10.0;
    p.time_step_s = 0.01;
    p.max_estimate_v = 0.2;
    AdaptiveLOSGuidance los{p};

    types::GuidanceInputs inputs;
    inputs.prev_point = types::Point{0.0, 0.0, 0.0};
    inputs.next_point = types::Point{1.0, 0.0, 0.0};
    inputs.current_position = types::Point{0.0, 0.0, 0.5};

    types::GuidanceOutputs O{};
    for (int i = 0; i < 10000; ++i) {
        O = los.calculate_outputs(inputs);
    }
    const double expected = 0.2 + std::atan(0.5 / 1.4);
    EXPECT_NEAR(O.theta_d, expected, 1e-9);
}

TEST(AdaptiveLosBoundsTest, T07_vertical_estimate_anti_windup) {
    AdaptiveLosParams p;
    p.lookahead_distance_h = 0.9;
    p.lookahead_distance_v = 1.4;
    p.adaptation_gain_h = 10.0;
    p.adaptation_gain_v = 10.0;
    p.time_step_s = 0.01;
    p.max_estimate_v = 0.5;
    p.max_pitch_angle = 0.4;
    AdaptiveLOSGuidance los{p};

    types::GuidanceInputs inputs;
    inputs.prev_point = types::Point{0.0, 0.0, 0.0};
    inputs.next_point = types::Point{1.0, 0.0, 0.0};
    inputs.current_position = types::Point{0.0, 0.0, 0.5};
    for (int i = 0; i < 10000; ++i) {
        los.calculate_outputs(inputs);
    }

    inputs.current_position = types::Point{0.0, 0.0, 0.0};
    const types::GuidanceOutputs O = los.calculate_outputs(inputs);

    EXPECT_GT(O.theta_d, 0.0);
    EXPECT_LT(O.theta_d, 0.4 - std::atan(0.5 / 1.4) + 0.05);
}

TEST(AdaptiveLosBoundsTest, T_reset_horizontal_keeps_vertical) {
    AdaptiveLosParams p;
    p.lookahead_distance_h = 0.9;
    p.lookahead_distance_v = 1.4;
    p.adaptation_gain_h = 1.0;
    p.adaptation_gain_v = 1.0;
    p.time_step_s = 0.01;
    AdaptiveLOSGuidance los{p};

    types::GuidanceInputs inputs;
    inputs.prev_point = types::Point{0.0, 0.0, 0.0};
    inputs.next_point = types::Point{1.0, 0.0, 0.0};
    inputs.current_position = types::Point{0.0, 0.3, 0.3};
    for (int i = 0; i < 1000; ++i) {
        los.calculate_outputs(inputs);
    }

    los.reset_horizontal();
    inputs.current_position = types::Point{0.0, 0.0, 0.0};
    const types::GuidanceOutputs O = los.calculate_outputs(inputs);

    EXPECT_NEAR(O.psi_d, 0.0, 1e-9);
    EXPECT_GT(O.theta_d, 0.01);
}

}  // namespace vortex::guidance::los
