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
 */
class VortexVioManager : public VioManager {

public:
  using VioManager::VioManager;

  /// Feed a depth image (CV_32FC1, metres) aligned with cam0
  void feed_measurement_depth(double timestamp, const cv::Mat &depth);

protected:
  /// Runs right after the new image is tracked: adds depth to the features, then does the normal update
  void do_feature_propagate_update(const ov_core::CameraData &message) override;

private:
  /// Gives every feature measured in cam0 at this timestamp the depth at its pixel
  void add_depth_to_features(double timestamp);

  /// Recent depth images (timestamp, image)
  std::mutex depth_mtx_;
  std::deque<std::pair<double, cv::Mat>> depth_buffer_;

  /// How far apart the depth and camera image timestamps can be (s)
  static constexpr double max_depth_time_offset_ = 0.01;

  /// How many depth images to keep
  static constexpr size_t max_depth_buffer_size_ = 10;
};

} // namespace ov_msckf

#endif // OV_MSCKF_VORTEX_VIO_MANAGER_H
