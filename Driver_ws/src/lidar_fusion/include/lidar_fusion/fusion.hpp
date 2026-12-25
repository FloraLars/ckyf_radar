#pragma once
#include <opencv2/core.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>
#include <optional>
#include <deque>

namespace lidar_fusion {
using Cloud = sensor_msgs::msg::PointCloud2;
using Output = vision_msgs::msg::Detection3DArray;
using Positions = std::vector<std::optional<cv::Point3d>>;

struct Observation {
  size_t box;
  int track, identity;  // B12347, R12347, G12347
  double score;
  cv::Point3d ray;
};

// Called only from the camera executor. Times are ROS seconds.
class Fusion {
 public:
  explicit Fusion(size_t capacity=10, double tolerance=0.080, double lifetime=0.500);
  bool update(Cloud::ConstSharedPtr cloud, double received);
  Cloud::ConstSharedPtr nearest(double stamp, double now);
  Output match(const std::vector<Observation>& cars, double stamp,
               Positions& positions, bool blue, double now);
  std::optional<double> offset_ms() const { return offset_ms_; }
 private:
  struct Sample { double stamp; Cloud::ConstSharedPtr cloud; };
  void prune(double now);
  size_t capacity_;
  double tolerance_, lifetime_, last_time_ = 0;
  std::deque<Sample> history_;
  std::optional<double> offset_ms_;
};
}
