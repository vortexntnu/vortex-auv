#include "velocity_controller/lib/3DOF_PID.hpp"
//#include "velocity_controller/lib/PID_controller.hpp"
#include <geometry_msgs/msg/detail/wrench_stamped__struct.hpp>
#include "velocity_controller/lib/controller.hpp"

PID_3DOF::PID_3DOF(PID_3DOF_params params, controller_params controller_params)
    : controller(controller_params),
    surge_controller(PID_params(params.surge,params.dt,tau_max[0],-tau_max[0])), 
    pitch_controller(PID_params(params.pitch,params.dt,tau_max[4],-tau_max[4])), 
    yaw_controller(PID_params(params.yaw,params.dt,tau_max[5],-tau_max[5]))
    {};

geometry_msgs::msg::WrenchStamped PID_3DOF::calculate_thrust(const State& /*state*/, const State& error_state) {
    geometry_msgs::msg::WrenchStamped u;
    u.wrench.force.set__x(surge_controller.calculate_thrust(error_state.surge));
    u.wrench.torque.set__y(pitch_controller.calculate_thrust(error_state.pitch,error_state.pitch_rate));
    u.wrench.torque.set__z(yaw_controller.calculate_thrust(error_state.yaw, error_state.yaw_rate));
    if(surge_controller.get_validity() && pitch_controller.get_validity() && yaw_controller.get_validity()){
        valid = true;
    } else {
        valid = false;
    }
    return u;
}

void PID_3DOF::reset_controller(int nr){
    switch (nr){
    case 0:
        surge_controller.reset_controller();
        pitch_controller.reset_controller();
        yaw_controller.reset_controller();
        break;
    case 1:
        surge_controller.reset_controller();
        break;
    case 2:
        pitch_controller.reset_controller();
        break;
    case 3:
        yaw_controller.reset_controller();
        break;
    }
    return;
}