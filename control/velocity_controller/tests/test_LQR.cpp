
#include <gtest/gtest.h>
#include <velocity_controller/lib/LQR_setup.hpp>
#include "velocity_controller/tests/controller_test_accessor.hpp"
#include "velocity_controller/utilities.hpp"
#include <Eigen/Dense>

// I test_LQR.cpp, før testene
class LQRTestAccessor {
public:
    static Eigen::Matrix<double, 8, 8> linearize(LQRController& c, const State& s) {
        return c.linearize(s);
    }
    static Eigen::Vector<double, 8> update_error(LQRController& c,
                                                  const State& error_state,
                                                  const State& state) {
        return c.update_error(error_state, state);
    }
    // Integral errors for surge, pitch and yaw
    static Eigen::Vector3d get_integrals(const LQRController& c) {
        return {c.integral_error_surge, c.integral_error_pitch, c.integral_error_yaw};
    }
};




namespace {

LQR_params make_valid_lqr_params(double interval = 0.01) {
    Eigen::Vector<double, 8> Q= Eigen::Vector<double, 8>(200.0, 32.84, 32.84, 15.0, 15.0, 100.0, 32.84, 32.84);
    Eigen::Vector<double, 3> R= Eigen::Vector<double, 3>(0.02, 3.1, 3.10);
    Eigen::Vector<double,6> inertia_matrix = Eigen::Vector<double,6>(30,30,30,2,3,4);
    Eigen::Matrix<double,6,6> D_low;
    D_low<<104.0,0,0,0,0,0, 0,46,0,0,0,0, 0,0,46,0,0,0,  0,0,0,46,0,0, 0,0,0,0,46,0, 0,0,0,0,0,46;
    Eigen::Matrix<double,6,6> D_high;
    D_high<<104.0,0,0,0,0,0, 0,46,0,0,0,0, 0,0,46,0,0,0,  0,0,0,46,0,0, 0,0,0,0,46,0, 0,0,0,0,0,46;
    return LQR_params(
        Q.asDiagonal(),
        R.asDiagonal(),
        inertia_matrix.asDiagonal(),
        D_low,
        D_high,
        interval);
}


controller_params make_dummy_controller_params() {
    controller_params p;
    p.num_dimensions = 3;
    p.num_thrusters = 8;

    p.thruster_position.resize(3, 8);
    p.thruster_position <<
        0.413892,  0.140095, -0.163904, -0.413892, -0.413892, -0.163904,  0.140095,  0.413892,  // x
        0.313022,  0.313022,  0.313022,  0.313022, -0.313022, -0.313022, -0.313022, -0.313022,  // y
        0.021736,  0.021736,  0.021736,  0.021736,  0.021736,  0.021736,  0.021736,  0.021736;  // z

    p.thruster_force_direction.resize(3, 8);
    p.thruster_force_direction <<
        0.70711,  0.00000,  0.00000, -0.70711, -0.70711,  0.00000,  0.00000,  0.70711,  // X (surge)
       -0.70711,  0.00000,  0.00000, -0.70711,  0.70711,  0.00000,  0.00000,  0.70711,  // Y (sway)
        0.00000,  1.00000,  1.00000,  0.00000,  0.00000,  1.00000,  1.00000,  0.00000;  // Z (heave)

    p.center_of_mass = Eigen::Vector3d(0.0, 0.0, 0.01);
    p.min_thrust = -40.0;
    p.max_thrust = 40.0;
    return p;
}

} // namespace

// ---------- Konstruktør / dimensjonsvalidering ----------

class LQRValidityTest : public ::testing::Test {
protected:
    controller_params cp = make_dummy_controller_params();
};

TEST_F(LQRValidityTest, ValidParamsProduceValidController) {
    LQRController lqr(make_valid_lqr_params(), cp);
    EXPECT_TRUE(lqr.get_validity());
}

TEST_F(LQRValidityTest, ZeroOrNegativeIntervalIsInvalid) {
    auto params = make_valid_lqr_params(/*interval=*/0.0);
    LQRController lqr(params, cp);
    EXPECT_FALSE(lqr.get_validity());
}

// ---------- Integral action, anti-windup and reset ----------

class LQRIntegralTest : public ::testing::Test {
protected:
    static constexpr double dt = 0.01;
    controller_params cp = make_dummy_controller_params();
    LQRController lqr{make_valid_lqr_params(dt), cp};

    geometry_msgs::msg::WrenchStamped run(const State& error, int steps) {
        geometry_msgs::msg::WrenchStamped wrench;
        for (int i = 0; i < steps; i++) {
            wrench = lqr.calculate_thrust(State{}, error);
        }
        return wrench;
    }

    void expect_integrals(double surge, double pitch, double yaw) {
        Eigen::Vector3d integrals = LQRTestAccessor::get_integrals(lqr);
        EXPECT_NEAR(integrals[0], surge, 1e-9);
        EXPECT_NEAR(integrals[1], pitch, 1e-9);
        EXPECT_NEAR(integrals[2], yaw, 1e-9);
    }
};

TEST_F(LQRIntegralTest, IntegralGrowsWhenNotSaturated) {
    State error(0.05, 0.02, -0.02);
    auto first = run(error, 1);
    auto last = run(error, 9);

    expect_integrals(10 * 0.05 * dt, 10 * 0.02 * dt, -10 * 0.02 * dt);
    // A constant error must give a growing output
    EXPECT_GT(last.wrench.force.x, first.wrench.force.x);
    EXPECT_GT(last.wrench.torque.y, first.wrench.torque.y);
    EXPECT_LT(last.wrench.torque.z, first.wrench.torque.z);
}

TEST_F(LQRIntegralTest, IntegralDoesNotGrowWhenSaturated) {
    run(State(1000.0, 1000.0, -1000.0), 10);
    for (int axis : {0, 4, 5}) {
        ASSERT_TRUE(ControllerTestAccessor::get_saturated(lqr, axis));
    }
    expect_integrals(0.0, 0.0, 0.0);
}

TEST_F(LQRIntegralTest, SaturatedSurgeDoesNotStopOtherIntegrals) {
    run(State(1000.0, 0.02, 0.02), 10);
    expect_integrals(0.0, 10 * 0.02 * dt, 10 * 0.02 * dt);
}

TEST_F(LQRIntegralTest, ResetClearsOnlySelectedIntegral) {
    State error(0.05, 0.02, 0.02);
    const double surge = 0.05 * dt, angle = 0.02 * dt;

    run(error, 1);
    lqr.reset_controller(1);
    expect_integrals(0.0, angle, angle);

    lqr.reset_controller(0);
    run(error, 1);
    lqr.reset_controller(2);
    expect_integrals(surge, 0.0, angle);

    lqr.reset_controller(0);
    run(error, 1);
    lqr.reset_controller(3);
    expect_integrals(surge, angle, 0.0);

    lqr.reset_controller(0);
    expect_integrals(0.0, 0.0, 0.0);
}

// ---------- linearize() ----------

TEST(LQRLinearizeTest, MatchesExpectedStateMatrix) {
    LQRController lqr(make_valid_lqr_params(), make_dummy_controller_params());

    State state{};
    state.sway = 0.4;
    state.heave = 0.2;
    state.roll_rate = 0.5;

    // Values from make_valid_lqr_params()
    const double m = 30.0, Ixx = 2.0, Iyy = 3.0, Izz = 4.0;
    const double d_surge = 104.0, d_pitch = 46.0, d_yaw = 46.0;
    const double v = state.sway, w = state.heave, p = state.roll_rate;

    // States: surge, pitch, yaw, pitch rate, yaw rate, integrals of surge, pitch and yaw
    Eigen::Matrix<double, 8, 8> expected = Eigen::Matrix<double, 8, 8>::Zero();
    // Damping
    expected(0, 0) = -d_surge / m;
    expected(3, 3) = -d_pitch / Iyy;
    expected(4, 4) = -d_yaw / Izz;
    // Coriolis
    expected(0, 3) = -w;
    expected(0, 4) = v;
    expected(3, 0) = m * w / Iyy;
    expected(4, 0) = -m * v / Izz;
    expected(3, 4) = -Ixx * p / Iyy;
    expected(4, 3) = Ixx * p / Izz;
    // The angles are the integrals of the rates
    expected(1, 3) = 1.0;
    expected(2, 4) = 1.0;
    // Integral states
    expected.block<3, 3>(5, 0).setIdentity();

    Eigen::Matrix<double, 8, 8> actual = LQRTestAccessor::linearize(lqr, state);
    EXPECT_TRUE(actual.isApprox(expected, 1e-9)) << "actual:\n" << actual << "\nexpected:\n" << expected;
}

// ---------- calculate_thrust: end-to-end ----------

class LQRCalculateThrustTest : public ::testing::Test {
protected:
    controller_params cp = make_dummy_controller_params();
    LQR_params params = make_valid_lqr_params();
    LQRController lqr{params, cp};
};

TEST_F(LQRCalculateThrustTest, ZeroErrorAndZeroRatesGivesNearZeroThrust) {
    State state{};   // alle hastigheter/vinkler = 0
    State error{};   // ingen feil
    auto wrench = lqr.calculate_thrust(state, error);
    EXPECT_NEAR(wrench.wrench.force.x, 0.0, 1e-6);
    EXPECT_NEAR(wrench.wrench.torque.y, 0.0, 1e-6);
    EXPECT_NEAR(wrench.wrench.torque.z, 0.0, 1e-6);
}

TEST_F(LQRCalculateThrustTest, PositiveSurgeErrorGivesPositiveForceX) {
    State state{};
    State error{};
    error.surge = 0.5;
    auto wrench = lqr.calculate_thrust(state, error);
    EXPECT_GT(wrench.wrench.force.x, 0.0);
}

TEST_F(LQRCalculateThrustTest, InvalidControllerReturnsDefaultWrench) {
    // Bruk ugyldige params for å trigge valid=false, og bekreft at
    // calculate_thrust IKKE prosesserer videre (krever fiks: legg til
    // early-return `if (!valid) return {};` i calculate_thrust)
    auto bad_params = make_valid_lqr_params(/*interval=*/0.0);
    LQRController invalid_lqr(bad_params, cp);
    ASSERT_FALSE(invalid_lqr.get_validity());

    State state{};
    State error{};
    error.surge = 100.0;  // stor feil - ville gitt stort utslag hvis den prosesserte
    auto wrench = invalid_lqr.calculate_thrust(state, error);
    EXPECT_DOUBLE_EQ(wrench.wrench.force.x, 0.0)
        << "calculate_thrust bør sjekke valid ved inngang og returnere "
           "tomt wrench for en ugyldig controller - mangler i dag";
}