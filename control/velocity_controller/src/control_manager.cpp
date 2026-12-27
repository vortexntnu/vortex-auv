#include "velocity_controller/control_manager.hpp"
#include "velocity_controller/lib/3DOF_PID.hpp"
#include "velocity_controller/lib/controller.hpp"
#include "vortex_msgs/msg/los_guidance.hpp"
#include "vortex/utils/math.hpp"

control_manager::control_manager(control_manager_params params) : params_(params) {}

bool control_manager::switch_controller(int nr) {
    switch (nr) {
        case 1:
            if (!controller_3DOF) throw std::runtime_error("PID_3DOF controller not initialized");
            params_.control_type = 1;
            break;
        case 2:
            if (!controller_LQR) throw std::runtime_error("LQR controller not initialized");
            params_.control_type = 2;
            break;
        default:
            throw std::invalid_argument("Invalid controller number. Must be 1 (PID) or 2 (LQR).");
    }

    return true;
}


geometry_msgs::msg::WrenchStamped control_manager::get_output(Guidance_data guidance_values, State current_state) {
    // TODO(henrimha): Do I need ssa here?
    angle ref_in_body =
        angle_NED_to_body({0, vortex::utils::math::ssa(guidance_values.pitch),
                           vortex::utils::math::ssa(guidance_values.yaw)},
                          current_state.get_angle());
    State error_state_body;
    error_state_body.surge = guidance_values.surge - current_state.surge;
    error_state_body.pitch = -ref_in_body.thetat;
    error_state_body.yaw = -ref_in_body.psit;
    error_state_body.pitch_rate=-current_state.pitch_rate;
    error_state_body.yaw_rate=-current_state.yaw_rate;
    error_state_body.roll_rate=-current_state.roll_rate;

    if (params_.anti_overshoot) {
        if (abs(error_state_body.yaw) < std::numbers::pi / 2 ||
            abs(error_state_body.pitch) < std::numbers::pi / 2) {
            error_state_body.surge =
                error_state_body.surge * cos(error_state_body.yaw) * cos(error_state_body.pitch);
        }
    }
    switch (params_.control_type) {
        case 1:
            if (!controller_3DOF) throw std::runtime_error("PID_3DOF controller not initialized");
            return controller_3DOF->calculate_thrust(current_state, error_state_body);
        case 2: {
            if (!controller_LQR) throw std::runtime_error("LQR controller not initialized");
            auto wrench = controller_LQR->calculate_thrust(current_state, error_state_body);
            if (controller_LQR->get_validity() || !params_.fallback || !controller_3DOF) {
                return wrench;
            }
            RCLCPP_ERROR(rclcpp::get_logger("control_manager"),
                         "LQR controller failed, falling back to PID");
            switch_controller(1);
            controller_3DOF->reset_controller();
            return controller_3DOF->calculate_thrust(current_state, error_state_body);
        }
        default:
            return geometry_msgs::msg::WrenchStamped();
    }
}
void control_manager::initialize_3DOF_controller(PID_3DOF_params params) {
    controller_3DOF = std::make_unique<PID_3DOF>(params, params_.control_params);
}

void control_manager::initialize_LQR_controller(LQR_params params) {
    controller_LQR = std::make_unique<LQRController>(params, params_.control_params);
}

bool control_manager::get_validity() {
    switch (params_.control_type) {
        case 1:
        if(!controller_3DOF)throw std::runtime_error("PID_3DOF controller not initialized");
        return controller_3DOF->get_validity();
        case 2:
            if(!controller_LQR) throw std::runtime_error("LQR controller not initialized");
            return controller_LQR->get_validity();
        default:
            return false;
    }
}

void control_manager::reset_controller(int nr) {
    switch (params_.control_type) {
        case 1:
            if(!controller_3DOF)throw std::runtime_error("PID_3DOF controller not initialized") ;
            controller_3DOF->reset_controller(nr);
            break;
        case 2:
            if(!controller_LQR) throw std::runtime_error("LQR controller not initialized");
            controller_LQR->reset_controller(nr);
            break;
    }
}

void control_manager::reset_controllers(){
    if(controller_3DOF){
        controller_3DOF->reset_controller();
    }
    if(controller_LQR){
        controller_LQR->reset_controller();
    }
}