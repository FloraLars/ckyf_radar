#pragma once
#include <opencv2/core.hpp>
#include <string>
#include <vector>

class QWidget;
namespace calibration {
// X_camera = R * X_field + t, distances in metres.
struct Pose {
  cv::Matx33d R;
  cv::Vec3d t;
};
struct Result {
  std::string error;
  Pose pose;
  std::vector<cv::Point2d> projected;
  double mean_error, max_error;
};

Result solve(const std::vector<cv::Point3d>& world, const std::vector<cv::Point2d>& pixels,
             const std::vector<double>& K, const std::vector<double>& distortion);
Pose relative(const Pose& main, const Pose& aux);
Pose compose(const Pose& main, const Pose& rel);
// Empty on success, otherwise a message for the calibration dialog.
std::string save(const std::string& path, const std::string& role, const Pose& pose, bool sync_aux);
bool open_dialog(QWidget* parent, const cv::Mat& rgb, const std::string& role,
                 const std::vector<double>& K, const std::vector<double>& distortion,
                 const std::string& points_path, const std::string& yaml_path);
}  // namespace calibration
