#include "los_guidance/lib/integral_los.hpp"
#include <gtest/gtest.h>
#include "los_guidance/lib/adaptive_los.hpp"

namespace vortex::guidance::los {

class IntegralLosTest : public ::testing::Test {
   protected:
    IntegralLosTest() : Ilos_{get_params()} {}

    IntegralLosParams get_params() {
        IntegralLosParams params;
        params.integral_gain_h = 0.5;
        params.integral_gain_v = 0.5;
        params.proportional_gain_h = 0.1;
        params.proportional_gain_v = 0.1;
        params.time_step_s = 0.01;
        return params;
    }

    IntegralLOSGuidance Ilos_;
    const double tol = 1e-9;
};

// Test commanded angles when drone is to the right of the track
TEST_F(IntegralLosTest, T01_test_commanded_angles) {
    types::GuidanceInputs inputs;
    inputs.prev_point = types::Point{0.0, 0.0, 0.0};
    inputs.next_point = types::Point{1.0, 0.0, 0.0};
    inputs.current_position = types::Point{0.0, 0.5, 0.0};

    const types::GuidanceOutputs O = Ilos_.calculate_outputs(inputs);

    // Heading cmd should be between -pi/2 and 0
    EXPECT_LT(O.psi_d, 0.0);
    EXPECT_GT(O.psi_d, -1.57);

    // Pitch cmd should be zero
    EXPECT_NEAR(O.theta_d, 0.0, tol);
}

// Test commanded angles when drone is to the left of the track
TEST_F(IntegralLosTest, T02_test_commanded_angles) {
    types::GuidanceInputs inputs;
    inputs.prev_point = types::Point{0.0, 0.0, 0.0};
    inputs.next_point = types::Point{1.0, 0.0, 0.0};
    inputs.current_position = types::Point{0.0, -0.5, 0.0};

    const types::GuidanceOutputs O = Ilos_.calculate_outputs(inputs);

    // Heading cmd should be between 0 and pi/2
    EXPECT_GT(O.psi_d, 0.0);
    EXPECT_LT(O.psi_d, 1.57);
    // Pitch cmd should be zero
    EXPECT_NEAR(O.theta_d, 0.0, tol);
}

// Test commanded angles when drone is under the track
TEST_F(IntegralLosTest, T03_test_commanded_angles) {
    types::GuidanceInputs inputs;
    inputs.prev_point = types::Point{0.0, 0.0, 0.0};
    inputs.next_point = types::Point{1.0, 0.0, 0.0};
    inputs.current_position = types::Point{0.0, 0.0, 0.5};

    const types::GuidanceOutputs O = Ilos_.calculate_outputs(inputs);

    // Heading cmd should be 0
    EXPECT_NEAR(O.psi_d, 0.0, tol);
    // Pitch cmd should be between 0 and pi/2
    EXPECT_GT(O.theta_d, 0.0);
    EXPECT_LT(O.theta_d, 1.57);
}

// Test commanded angles when drone is above the track
TEST_F(IntegralLosTest, T04_test_commanded_angles) {
    types::GuidanceInputs inputs;
    inputs.prev_point = types::Point{0.0, 0.0, 0.0};
    inputs.next_point = types::Point{1.0, 0.0, 0.0};
    inputs.current_position = types::Point{0.0, 0.0, -0.5};

    const types::GuidanceOutputs O = Ilos_.calculate_outputs(inputs);

    // Heading cmd should be 0
    EXPECT_NEAR(O.psi_d, 0.0, tol);
    // Pitch cmd should be between -pi/2 and 0
    EXPECT_LT(O.theta_d, 0.0);
    EXPECT_GT(O.theta_d, -1.57);
}

// Test commanded angles when drone is above and to the right of the track

TEST_F(IntegralLosTest, T05_test_commanded_angles) {
    types::GuidanceInputs inputs;
    inputs.prev_point = types::Point{0.0, 0.0, 0.0};
    inputs.next_point = types::Point{1.0, 0.0, 0.0};
    inputs.current_position = types::Point{0.0, 0.5, -0.5};

    const types::GuidanceOutputs O = Ilos_.calculate_outputs(inputs);

    // Heading cmd should be between -pi/2 and 0
    EXPECT_LT(O.psi_d, 0.0);
    EXPECT_GT(O.psi_d, -1.57);
    // Pitch cmd should be between -pi/2 and 0
    EXPECT_LT(O.theta_d, 0.0);
    EXPECT_GT(O.theta_d, -1.57);
}

TEST(IntegralLosAntiWindupTest, T_vertical_integral_anti_windup) {
    IntegralLosParams p;
    p.proportional_gain_h = 0.5;
    p.proportional_gain_v = 0.5;
    p.integral_gain_h = 1.0;
    p.integral_gain_v = 1.0;
    p.time_step_s = 0.01;
    p.max_pitch_angle = 0.4;
    IntegralLOSGuidance los{p};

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
    EXPECT_LT(O.theta_d, std::atan(std::tan(0.4) - 0.25) + 0.05);
}

TEST(IntegralLosAntiWindupTest, T_reset_horizontal_keeps_vertical) {
    IntegralLosParams p;
    p.proportional_gain_h = 0.5;
    p.proportional_gain_v = 0.5;
    p.integral_gain_h = 1.0;
    p.integral_gain_v = 1.0;
    p.time_step_s = 0.01;
    IntegralLOSGuidance los{p};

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
