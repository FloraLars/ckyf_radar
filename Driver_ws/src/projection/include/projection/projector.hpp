#pragma once

#include <opencv2/core.hpp>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace projection {
class Projector {
 public:
  // Row-major calibration. X_camera = R * X_field + t. Distances in metres.
  Projector(const std::string& mesh, const std::vector<double>& K,
            const std::vector<double>& distortion, const std::vector<double>& R,
            const std::vector<double>& t);
  ~Projector();
  bool ready() const { return bool(impl_); }
  std::optional<cv::Point3d> pixel_to_world(cv::Point2d pixel) const;
  std::optional<cv::Point3d> vehicle_position(const cv::Rect2d& box) const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace projection
