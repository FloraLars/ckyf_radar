#pragma once
#include <opencv2/core.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>
#include <optional>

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

// Single-threaded. The latest message replaces the previous one, including empty clouds.
class Fusion {
 public:
  bool update(const Cloud& cloud, double received);
  Output match(const std::vector<Observation>& cars, double stamp,
               Positions& positions, bool blue = false) const;
 private:
  double received_ = 0, stamp_ = 0;
  std::vector<cv::Point3d> points_;
};
}
