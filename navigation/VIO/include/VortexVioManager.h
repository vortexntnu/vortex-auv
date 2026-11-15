#ifndef OV_MSCKF_VORTEX_VIO_MANAGER_H
#define OV_MSCKF_VORTEX_VIO_MANAGER_H

#include <deque>
#include <mutex>
#include <utility>

#include <opencv2/core/mat.hpp>

#include "core/VioManager.h"

namespace ov_msckf {

/**
 * @brief Upstream VioManager with Vortex additions.
 *
 * Depth: features tracked in cam0 get their depth from a depth camera aligned with cam0.
 * FeatureInitializer then uses that depth instead of triangulating (see open_vins_overrides/).
 *
 * Depth mask: cam0 pixels with no depth (or farther than depth_mask_max_dist) are masked out of tracking,
 * so the feature budget goes to points close enough to triangulate.
 */
class VortexVioManager : public VioManager {

public:
  using VioManager::VioManager;

  /// Feed a depth image (CV_32FC1, metres, 0 = no reading) aligned with cam0
  void feed_measurement_depth(double timestamp, const cv::Mat &depth);

  /// Mask cam0 pixels without depth or farther than this (m) out of tracking. 0 disables the mask.
  void set_depth_mask_max_dist(double max_dist) { depth_mask_max_dist_ = max_dist; }

protected:
  /// Adds the depth mask to cam0, then tracks and updates as normal
  void track_image_and_update(const ov_core::CameraData &message) override;

  /// Runs right after the new image is tracked: adds depth to the features, then does the normal update
  void do_feature_propagate_update(const ov_core::CameraData &message) override;

private:
  /// Depth image closest in time to this timestamp, or empty if none is within max_offset (s)
  cv::Mat closest_depth(double timestamp, double max_offset);

  /// Gives every feature measured in cam0 at this timestamp the depth at its pixel
  void add_depth_to_features(double timestamp);

  /// Recent depth images (timestamp, image)
  std::mutex depth_mtx_;
  std::deque<std::pair<double, cv::Mat>> depth_buffer_;

  /// How far apart the depth and camera image timestamps can be when reading a feature's depth (s)
  static constexpr double max_depth_time_offset_ = 0.01;

  /// The mask tolerates more, since the near/far border barely moves between frames (s)
  static constexpr double max_mask_time_offset_ = 0.1;

  /// How many depth images to keep
  static constexpr size_t max_depth_buffer_size_ = 10;

  double depth_mask_max_dist_ = 0.0;
};

} // namespace ov_msckf

#endif // OV_MSCKF_VORTEX_VIO_MANAGER_H
