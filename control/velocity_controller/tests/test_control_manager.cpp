#include <gtest/gtest.h>
#include <limits>
#include "velocity_controller/control_manager.hpp"
#include "velocity_controller/utilities.hpp"
#include "velocity_controller/tests/controller_test_accessor.hpp"


namespace {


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

PID_3DOF_params make_valid_pid3dof_params(double dt = 0.01) {
    PID_3DOF_params p;
    p.surge = {500.0, 50.0, 5.0};
    p.pitch = {60.0, 8.0, 12.0};
    p.yaw   = {10.0, 1.0, 5.0};
    p.dt = dt;
    return p;
}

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

control_manager_params make_manager_params(int control_type, bool anti_overshoot) {
    control_manager_params p;
    p.control_type = control_type;
    p.anti_overshoot = anti_overshoot;
    p.fallback = false;
    p.control_params = make_dummy_controller_params();
    return p;
}

}  // namespace

// ---------- Guard mot uinitialisert controller ----------
TEST(ControlManagerGuardTest, GetOutputThrowsIfPIDNotInitialized) {
    control_manager cm(make_manager_params(1, false));
    Guidance_data guidance{};
    State state{};
    EXPECT_THROW(cm.get_output(guidance, state), std::runtime_error);
}

TEST(ControlManagerGuardTest, GetOutputThrowsIfLQRNotInitialized) {
    control_manager cm(make_manager_params(2, false));
    Guidance_data guidance{};
    State state{};
    EXPECT_THROW(cm.get_output(guidance, state), std::runtime_error);
}

TEST(ControlManagerGuardTest, GetValidityThrowsIfNotInitialized) {
    control_manager cm(make_manager_params(1, false));
    EXPECT_THROW(cm.get_validity(), std::runtime_error);
}


TEST(ControlManagerGuardTest, GetOutputWorksAfterInitialization) {
    control_manager cm(make_manager_params(1, false));
    cm.initialize_3DOF_controller(make_valid_pid3dof_params());

    Guidance_data guidance{};
    State state{};
    EXPECT_NO_THROW(cm.get_output(guidance, state));
}

// ---------- Ugyldig control_type: default-gren, ingen guard nødvendig ----------

TEST(ControlManagerTest, InvalidControlTypeReturnsDefaultWrenchWithoutThrowing) {
    control_manager cm(make_manager_params(99, false));
    Guidance_data guidance{};
    State state{};
    geometry_msgs::msg::WrenchStamped wrench;
    EXPECT_NO_THROW(wrench = cm.get_output(guidance, state));
    EXPECT_DOUBLE_EQ(wrench.wrench.force.x, 0.0);
    EXPECT_DOUBLE_EQ(wrench.wrench.torque.y, 0.0);
    EXPECT_DOUBLE_EQ(wrench.wrench.torque.z, 0.0);
}

TEST(ControlManagerTest, InvalidControlTypeGetValidityReturnsFalse) {
    control_manager cm(make_manager_params(99, false));
    EXPECT_FALSE(cm.get_validity());
}

// ---------- Anti-overshoot: grensetest rundt ±pi/2 ----------
// Disse fanger opp den tidligere abs()-relaterte bugen fra control_manager.cpp
// (dobbeltsjekk at fiksen fortsatt gjelder etter eventuelle endringer).

class ControlManagerAntiOvershootTest : public ::testing::Test {
protected:
    control_manager cm{make_manager_params(1, /*anti_overshoot=*/true)};

    void SetUp() override {
        cm.initialize_3DOF_controller(make_valid_pid3dof_params());
    }
};


TEST_F(ControlManagerAntiOvershootTest, SurgeScaledWhenYawWellWithinThreshold) {
    Guidance_data guidance{};
    guidance.surge = 1.0;
    guidance.yaw = 0.5;   // godt innenfor pi/2, guidance.pitch = 0
    State state{};        // identitet - alle vinkler 0

    // Analytisk utledning (current_state er identitet, så
    // error_state_body.yaw = guidance.yaw, error_state_body.pitch = guidance.pitch = 0):
    double expected_error_surge = guidance.surge * std::cos(guidance.yaw) * std::cos(0.0);
    // expected_error_surge = 1.0 * cos(0.5) * 1.0 ≈ 0.8775825618903728

    // Surge-PID: kp=500, ki=50, kd=5, dt=0.01, integral/previous_error starter på 0
    double dt = 0.01;
    double integral = expected_error_surge * dt;
    double derivative_term = 5.0 * (expected_error_surge - 0.0) / dt;
    double raw_output = 500.0 * expected_error_surge + 50.0 * integral + derivative_term;

    // Hent faktisk tau_max[0] for denne fixturen og klem forventningen deretter,
    // slik at testen er korrekt uansett hva geometrien i controller_params gir
    control_manager cm_probe(make_manager_params(1, true));
    cm_probe.initialize_3DOF_controller(make_valid_pid3dof_params());
    // NB: krever at control_manager eksponerer sin interne PID_3DOF for accessoren,
    // ELLER at vi bygger en frittstående PID_3DOF med samme controller_params
    // kun for å lese tau_max - se kommentar under testen.
    PID_3DOF probe_pid(make_valid_pid3dof_params(), make_dummy_controller_params());
    double tau_max_surge = ControllerTestAccessor::get_tau_max(probe_pid)[0];

    double expected_output = std::clamp(raw_output, -tau_max_surge, tau_max_surge);

    auto wrench = cm.get_output(guidance, state);
    EXPECT_NEAR(wrench.wrench.force.x, expected_output, 1e-6);
}

TEST_F(ControlManagerAntiOvershootTest, BoundaryJustBelowPiOverTwo) {
    Guidance_data guidance{};
    guidance.surge = 2.0;
    guidance.yaw = 1.5;  // < pi/2 (1.5708) -> skal trigge skalering
    State state{};
    auto wrench_scaled = cm.get_output(guidance, state);

    cm.reset_controllers();
    guidance.yaw = 1.6;  // > pi/2 -> skal IKKE trigge skalering
    auto wrench_unscaled = cm.get_output(guidance, state);

    // De to skal gi ULIK oppførsel - hvis abs()-bugen er tilbake, vil de
    // uventet gi samme (feil) resultat
    EXPECT_NE(wrench_scaled.wrench.force.x, wrench_unscaled.wrench.force.x);
}

TEST_F(ControlManagerAntiOvershootTest, AntiOvershootDisabledSurgeNeverScaled) {
    control_manager cm_no_overshoot(make_manager_params(1, /*anti_overshoot=*/false));
    cm_no_overshoot.initialize_3DOF_controller(make_valid_pid3dof_params());

    Guidance_data guidance{};
    guidance.surge = 2.0;
    guidance.yaw = 0.1;  // ville trigget skalering hvis anti_overshoot var true
    State state{};
    auto wrench_low_yaw = cm_no_overshoot.get_output(guidance, state);

    cm_no_overshoot.reset_controllers();
    guidance.yaw = 3.0;  // stor yaw - skal fortsatt IKKE skalere siden flagget er av
    auto wrench_high_yaw = cm_no_overshoot.get_output(guidance, state);

    // Uten anti_overshoot skal surge-bidraget være identisk uansett yaw,
    // siden error_state_body.surge alltid er guidance.surge - current_state.surge
    EXPECT_DOUBLE_EQ(wrench_low_yaw.wrench.force.x, wrench_high_yaw.wrench.force.x);
}

// ---------- reset_controllers: delegering med riktig nr ----------

TEST(ControlManagerTest, ResetControllerResetsOnlySelectedAxis) {
    control_manager cm(make_manager_params(1, false));
    cm.initialize_3DOF_controller(make_valid_pid3dof_params());

    Guidance_data guidance{0.05, 0.1, 0.0};  // small enough to avoid saturation
    State state{};
    auto first = cm.get_output(guidance, state);
    auto before = first;
    for (int i = 0; i < 10; i++) {
        before = cm.get_output(guidance, state);
    }

    cm.reset_controller(1);  // surge only
    auto after = cm.get_output(guidance, state);
    EXPECT_NEAR(after.wrench.force.x, first.wrench.force.x, 1e-9);
    EXPECT_GT(after.wrench.torque.y, before.wrench.torque.y);  // pitch integral is kept

    cm.reset_controllers();
    after = cm.get_output(guidance, state);
    EXPECT_NEAR(after.wrench.force.x, first.wrench.force.x, 1e-9);
    EXPECT_NEAR(after.wrench.torque.y, first.wrench.torque.y, 1e-9);
}

// ---------- Fallback from LQR to PID ----------

class ControlManagerFallbackTest : public ::testing::Test {
protected:
    // R must be invertible, so a zero input cost makes the solver fail
    static LQR_params make_unsolvable_lqr_params() {
        LQR_params p = make_valid_lqr_params();
        p.R.setZero();
        return p;
    }

    static control_manager make_manager(const LQR_params& lqr_params, bool fallback) {
        control_manager_params p = make_manager_params(2, false);
        p.fallback = fallback;
        control_manager cm(p);
        cm.initialize_3DOF_controller(make_valid_pid3dof_params());
        cm.initialize_LQR_controller(lqr_params);
        return cm;
    }

    // The output a pure PID manager gives for the same input
    void expect_same_as_pid(control_manager& cm, int steps) {
        control_manager pid(make_manager_params(1, false));
        pid.initialize_3DOF_controller(make_valid_pid3dof_params());
        for (int i = 0; i < steps; i++) {
            auto actual = cm.get_output(guidance, state);
            auto expected = pid.get_output(guidance, state);
            EXPECT_NE(actual.wrench.force.x, 0.0);
            EXPECT_DOUBLE_EQ(actual.wrench.force.x, expected.wrench.force.x);
            EXPECT_DOUBLE_EQ(actual.wrench.torque.y, expected.wrench.torque.y);
            EXPECT_DOUBLE_EQ(actual.wrench.torque.z, expected.wrench.torque.z);
        }
    }

    Guidance_data guidance{0.05, 0.1, 0.1};
    State state{};
};

TEST_F(ControlManagerFallbackTest, SolverFailureSwitchesToPID) {
    auto cm = make_manager(make_unsolvable_lqr_params(), true);
    ASSERT_TRUE(cm.get_validity());  // LQR is only invalid after the solver has run
    expect_same_as_pid(cm, 3);
    EXPECT_TRUE(cm.get_validity());  // PID is now the active controller
}

TEST_F(ControlManagerFallbackTest, FailureDuringOperationSwitchesToPID) {
    auto cm = make_manager(make_valid_lqr_params(), true);
    cm.get_output(guidance, state);
    ASSERT_TRUE(cm.get_validity());

    // Sway is used in the LQR linearization, but not by the PID
    state.sway = std::numeric_limits<double>::quiet_NaN();
    expect_same_as_pid(cm, 3);

    // The switch is permanent, also after the state is valid again
    state.sway = 0.0;
    cm.reset_controllers();
    expect_same_as_pid(cm, 3);
}

TEST_F(ControlManagerFallbackTest, InvalidLQRParametersSwitchToPID) {
    auto cm = make_manager(make_valid_lqr_params(/*interval=*/0.0), true);
    ASSERT_FALSE(cm.get_validity());
    expect_same_as_pid(cm, 3);
    EXPECT_TRUE(cm.get_validity());
}

TEST_F(ControlManagerFallbackTest, FallbackDisabledGivesZeroThrust) {
    auto cm = make_manager(make_unsolvable_lqr_params(), false);
    auto wrench = cm.get_output(guidance, state);
    EXPECT_FALSE(cm.get_validity());
    EXPECT_DOUBLE_EQ(wrench.wrench.force.x, 0.0);
    EXPECT_DOUBLE_EQ(wrench.wrench.torque.y, 0.0);
    EXPECT_DOUBLE_EQ(wrench.wrench.torque.z, 0.0);
}

TEST_F(ControlManagerFallbackTest, HealthyLQRDoesNotSwitch) {
    auto cm = make_manager(make_valid_lqr_params(), true);
    LQRController lqr(make_valid_lqr_params(), make_dummy_controller_params());
    // At zero attitude the body-frame errors equal the references
    State error(guidance.surge, guidance.pitch, guidance.yaw);
    auto expected = lqr.calculate_thrust(state, error);
    auto actual = cm.get_output(guidance, state);
    ASSERT_TRUE(lqr.get_validity());
    EXPECT_NE(actual.wrench.force.x, 0.0);
    EXPECT_NEAR(actual.wrench.force.x, expected.wrench.force.x, 1e-9);
}
