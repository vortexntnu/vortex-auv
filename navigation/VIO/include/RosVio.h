#ifndef OV_MSCKF_ROS_VIO_H
#define OV_MSCKF_ROS_VIO_H

#include <mutex>

#include "VortexVioManager.h"
#include "ros/ROS2Visualizer.h"

namespace ov_msckf {

/**
 * @brief Upstream ROS2Visualizer, but the published pose starts at the benchmark odometry pose.
 *
 * out = benchmark_start * (vio_start^-1 * pose)
 * With no `benchmark_topic` in the config, the output simply starts at zero.
 * Uses the output hooks added in open_vins_overrides/ov_msckf/src/ros/ROS2Visualizer.h.
 * Also forwards depth images to VortexVioManager.
 */
class RosVio : public ROS2Visualizer {

public:
  RosVio(std::shared_ptr<rclcpp::Node> node, std::shared_ptr<VortexVioManager> app) : ROS2Visualizer(node, app), vortex_app_(app) {}

  /// Upstream subscribers plus the optional benchmark odometry and depth image
  void setup_subscribers(std::shared_ptr<ov_core::YamlParser> parser);

protected:
  bool transform_output_pose(Eigen::Vector4d &q_xyzw, Eigen::Vector3d &p) override;
  void transform_output_cov(Eigen::Matrix<double, 6, 6> &cov_posori) override;

private:
  /// Saves the offset the first time VIO is initialized and the benchmark pose is known
  bool set_offset_if_needed();

  std::shared_ptr<VortexVioManager> vortex_app_;

  std::string benchmark_topic_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_benchmark_;
  std::mutex mtx_;

  /// Depth images are converted to CV_32FC1 (metres) and passed on to VortexVioManager
  std::string depth_image_topic_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_depth_image_;

  /// Latest benchmark pose
  bool have_bench_ = false;
  Eigen::Matrix3d rot_bench_ = Eigen::Matrix3d::Identity();
  Eigen::Vector3d pos_bench_ = Eigen::Vector3d::Zero();

  /// Offset from the OpenVINS global frame to the output frame
  bool have_offset_ = false;
  Eigen::Matrix3d rot_off_ = Eigen::Matrix3d::Identity();
  Eigen::Vector3d pos_off_ = Eigen::Vector3d::Zero();
};

} // namespace ov_msckf

#endif // OV_MSCKF_ROS_VIO_H
