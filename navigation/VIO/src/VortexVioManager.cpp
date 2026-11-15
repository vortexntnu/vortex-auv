#include "../include/VortexVioManager.h"

#include <cmath>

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

void VortexVioManager::do_feature_propagate_update(const ov_core::CameraData &message) {
  add_depth_to_features(message.timestamp);
  VioManager::do_feature_propagate_update(message);
}

void VortexVioManager::add_depth_to_features(double timestamp) {
  // Find the depth image closest in time to this camera image
  cv::Mat depth;
  {
    std::lock_guard<std::mutex> lck(depth_mtx_);
    double best_offset = max_depth_time_offset_;
    for (const auto &stamped : depth_buffer_) {
      double offset = std::abs(stamped.first - timestamp);
      if (offset <= best_offset) {
        best_offset = offset;
        depth = stamped.second;
      }
    }
  }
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
