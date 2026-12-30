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

enum class Mode { Armor, Track };
struct Comparison {
  const char* reason = "no_cluster";
  std::optional<cv::Point3d> point;  // Assigned cluster or nearest candidate in rm_frame.
  double distance = 0;
};
struct Diagnostics {
  std::optional<double> nearest_ms;
  const char* status = "no_cluster";
  size_t points = 0;
  std::vector<Comparison> comparisons;  // Same order as observations.
};

// No image ownership. Box indices refer only to this source frame.
struct CameraResult {
  double stamp;
  uint64_t seq;
  size_t boxes;
  int tracked;
  bool calibrated, report;
  std::vector<Observation> observations;
};

// Called only from the camera executor. Times are ROS seconds.
class Fusion {
 public:
  explicit Fusion(size_t capacity=10, double tolerance=0.080, double lifetime=0.500);
  void reset();
  void enqueue(CameraResult frame);
  std::optional<CameraResult> takeReady(double now, double max_age);
  bool update(Cloud::ConstSharedPtr cloud, double received);
  Cloud::ConstSharedPtr nearest(double stamp, double now);
  Output match(const std::vector<Observation>& cars, double stamp,
               Positions& positions, bool blue, double now,
               Mode mode = Mode::Armor, Diagnostics* debug = nullptr);
  std::optional<double> offset_ms() const { return offset_ms_; }
 private:
  struct Sample { double stamp; Cloud::ConstSharedPtr cloud; };
  const Sample* closest(double stamp, double now);
  void prune(double now);
  size_t capacity_;
  double tolerance_, lifetime_, last_time_ = 0;
  std::deque<Sample> history_;
  std::deque<CameraResult> pending_;
  std::optional<double> offset_ms_;
};
}
