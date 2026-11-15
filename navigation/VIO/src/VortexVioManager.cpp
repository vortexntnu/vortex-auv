#include "../include/VortexVioManager.h"

#include <cmath>

#include <opencv2/core.hpp>

#include "feat/Feature.h"
#include "feat/FeatureDatabase.h"
#include "track/TrackBase.h"

using namespace ov_msckf;

void VortexVioManager::feed_measurement_depth(double timestamp, const cv::Mat &depth) {
  std::lock_guard<std::mutex> lck(depth_mtx_);
  depth_buffer_.emplace_back(timestamp, depth);
  while (depth_buffer_.size() > max_depth_buffer_size_)
    depth_buffer_.pop_front();
}

cv::Mat VortexVioManager::closest_depth(double timestamp, double max_offset) {
  std::lock_guard<std::mutex> lck(depth_mtx_);
  cv::Mat depth;
  double best_offset = max_offset;
  for (const auto &stamped : depth_buffer_) {
    double offset = std::abs(stamped.first - timestamp);
    if (offset <= best_offset) {
      best_offset = offset;
      depth = stamped.second;
    }
  }
  return depth;
}

void VortexVioManager::track_image_and_update(const ov_core::CameraData &message) {
  if (depth_mask_max_dist_ <= 0.0) {
    VioManager::track_image_and_update(message);
    return;
  }

  // No depth image for this frame: track the whole image rather than nothing
  cv::Mat depth = closest_depth(message.timestamp, max_mask_time_offset_);
  ov_core::CameraData masked = message;
  for (size_t i = 0; i < masked.sensor_ids.size(); i++) {
    if (masked.sensor_ids.at(i) != 0 || depth.empty() || depth.size() != masked.masks.at(i).size())
      continue;
    // 255 = do not track. No reading is 0, so it fails the > 0 test
    cv::Mat usable = (depth > 0.0f) & (depth <= depth_mask_max_dist_);
    cv::Mat mask;
    cv::bitwise_or(masked.masks.at(i), ~usable, mask);
    masked.masks.at(i) = mask;
  }
  VioManager::track_image_and_update(masked);
}

void VortexVioManager::do_feature_propagate_update(const ov_core::CameraData &message) {
  add_depth_to_features(message.timestamp);
  VioManager::do_feature_propagate_update(message);
}

void VortexVioManager::add_depth_to_features(double timestamp) {
  cv::Mat depth = closest_depth(timestamp, max_depth_time_offset_);
  if (depth.empty())
    return;

  // The depth camera is aligned with cam0, so only cam0 measurements get a depth
  for (const auto &feat : trackFEATS->get_feature_database()->features_containing(timestamp, false, true)) {
    auto times = feat->timestamps.find(0);
    if (times == feat->timestamps.end() || times->second.empty() || times->second.back() != timestamp)
      continue;

    const Eigen::VectorXf &uv = feat->uvs.at(0).back();
    int u = (int)std::lround(uv(0));
    int v = (int)std::lround(uv(1));
    if (u < 0 || v < 0 || u >= depth.cols || v >= depth.rows)
      continue;

    float d = depth.at<float>(v, u);
    if (!std::isfinite(d) || d <= 0.0f)
      continue;
    feat->depth = d;
    feat->depth_timestamp = timestamp;
  }
}
