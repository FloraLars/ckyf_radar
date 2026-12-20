#pragma once

#include <opencv2/core.hpp>
#include <rclcpp/clock.hpp>

#include <atomic>
#include <cstdint>
#include <memory>
#include <vector>

namespace scheduler {

inline std::atomic<double> g_timestamp_sec{0.0};

inline double ros_now_sec() {
  return rclcpp::Clock{RCL_ROS_TIME}.now().seconds();
}

inline void tick_global_timestamp() {
  g_timestamp_sec.store(ros_now_sec());
}

struct Frame {
  std::shared_ptr<const cv::Mat> image;
  uint64_t seq = 0;
  double stamp = 0.0;
};

struct Box {
  float x1 = 0.0f;
  float y1 = 0.0f;
  float x2 = 0.0f;
  float y2 = 0.0f;
  float score = 0.0f;
  int cls = -1;
};

struct Result {
  Frame frame;
  std::vector<Box> boxes;
};

}  // namespace scheduler
