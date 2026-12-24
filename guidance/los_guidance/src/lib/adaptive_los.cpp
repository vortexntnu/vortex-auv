#include <los_guidance/lib/adaptive_los.hpp>

#include "los_guidance/lib/types.hpp"

#include <algorithm>
#include <stdexcept>

namespace vortex::guidance::los {

AdaptiveLOSGuidance::AdaptiveLOSGuidance(const AdaptiveLosParams& params)
    : params_{params} {
    if (params.lookahead_distance_h <= 0.0 ||
        params.lookahead_distance_v <= 0.0 || params.adaptation_gain_h <= 0.0 ||
        params.adaptation_gain_v <= 0.0 || params.time_step_s <= 0.0 ||
        params.max_estimate_h <= 0.0 || params.max_estimate_v <= 0.0 ||
        params.max_pitch_angle <= 0.0) {
        throw std::invalid_argument(
            "AdaptiveLOSGuidance: all params must be > 0");
    }
}

void AdaptiveLOSGuidance::reset() {
    beta_c_hat_ = 0.0;
    alpha_c_hat_ = 0.0;
}

void AdaptiveLOSGuidance::update_angles(const types::GuidanceInputs& inputs) {
    const double dx = inputs.next_point.x - inputs.prev_point.x;
    const double dy = inputs.next_point.y - inputs.prev_point.y;
    const double dz = inputs.next_point.z - inputs.prev_point.z;

    path_heading_ = std::atan2(dy, dx);
    path_pitch_ = std::atan2(-dz, std::sqrt(dx * dx + dy * dy));

    rotation_y_ = Eigen::AngleAxisd(path_pitch_, Eigen::Vector3d::UnitY());
    rotation_z_ = Eigen::AngleAxisd(path_heading_, Eigen::Vector3d::UnitZ());
}

const types::CrossTrackError AdaptiveLOSGuidance::calculate_crosstrack_error(
    const types::GuidanceInputs& inputs) {
    const types::Point difference = inputs.current_position - inputs.prev_point;
    const Eigen::Vector3d difference_vector = difference.as_vector();

    const Eigen::Vector3d cross_track_error =
        rotation_y_.transpose() * rotation_z_.transpose() * difference_vector;

    return types::CrossTrackError::from_vector(cross_track_error);
}

double AdaptiveLOSGuidance::pitch_command(
    double alpha_c_hat,
    const types::CrossTrackError& cross_track_error) const {
    return path_pitch_ + alpha_c_hat +
           std::atan(cross_track_error.z_e / params_.lookahead_distance_v);
}

void AdaptiveLOSGuidance::update_adaptive_estimates(
    const types::CrossTrackError& cross_track_error) {
    const double denom_h =
        std::sqrt(params_.lookahead_distance_h * params_.lookahead_distance_h +
                  cross_track_error.y_e * cross_track_error.y_e);
    const double denom_v =
        std::sqrt(params_.lookahead_distance_v * params_.lookahead_distance_v +
                  cross_track_error.z_e * cross_track_error.z_e);

    const double beta_dot = params_.adaptation_gain_h *
                            (params_.lookahead_distance_h / denom_h) *
                            cross_track_error.y_e;
    const double alpha_dot = params_.adaptation_gain_v *
                             (params_.lookahead_distance_v / denom_v) *
                             cross_track_error.z_e;

    beta_c_hat_ = std::clamp(beta_c_hat_ + beta_dot * params_.time_step_s,
                             -params_.max_estimate_h, params_.max_estimate_h);

    const double theta = pitch_command(alpha_c_hat_, cross_track_error);
    const bool saturated_up =
        theta >= params_.max_pitch_angle && alpha_dot > 0.0;
    const bool saturated_down =
        theta <= -params_.max_pitch_angle && alpha_dot < 0.0;
    if (!saturated_up && !saturated_down) {
        alpha_c_hat_ =
            std::clamp(alpha_c_hat_ + alpha_dot * params_.time_step_s,
                       -params_.max_estimate_v, params_.max_estimate_v);
    }
}

types::GuidanceOutputs AdaptiveLOSGuidance::calculate_outputs(
    const types::GuidanceInputs& inputs) {
    update_angles(inputs);

    const types::CrossTrackError cross_track_error =
        calculate_crosstrack_error(inputs);

    update_adaptive_estimates(cross_track_error);

    const double desired_yaw =
        path_heading_ - beta_c_hat_ -
        std::atan(cross_track_error.y_e / params_.lookahead_distance_h);

    const double desired_pitch = pitch_command(alpha_c_hat_, cross_track_error);

    return types::GuidanceOutputs{desired_yaw, desired_pitch};
}

}  // namespace vortex::guidance::los
