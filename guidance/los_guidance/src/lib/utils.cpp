#include "los_guidance/lib/utils.hpp"
#include <stdexcept>

namespace vortex::guidance::los::utils {

YAML::Node load_yaml_config(const std::string& yaml_file_path) {
    try {
        YAML::Node config = YAML::LoadFile(yaml_file_path);
        return config;
    } catch (const YAML::Exception& e) {
        throw std::runtime_error(
            std::string("Failed to load LOS config file '") + yaml_file_path +
            "': " + e.what());
    }
}

bool has_passed_waypoint(const types::GuidanceInputs& inputs) {
    const Eigen::Vector3d segment =
        (inputs.next_point - inputs.prev_point).as_vector();
    const double segment_length = segment.norm();
    if (segment_length < 1e-6) {
        return false;
    }
    const Eigen::Vector3d to_goal =
        (inputs.next_point - inputs.current_position).as_vector();
    return to_goal.dot(segment / segment_length) <= 0.0;
}

}  // namespace vortex::guidance::los::utils
