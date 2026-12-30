#pragma once

#include <string>
#include <vector>

namespace hik_camera {

struct CameraParams {
  std::string serial;
  int width = 0;
  int height = 0;
  double exposure_time = 10000.0;
  double gain = 16.0;
  double acquisition_rate = 15.0;
  std::vector<double> K;
  std::vector<double> dist_coeffs;
  std::vector<double> R;
  std::vector<double> t;
};

struct PackageConfig {
  CameraParams camera;
  int buffer_size = 10;
  double camera_wait_ms = 200, max_time_diff_ms = 80, max_buffer_age_ms = 500;
  static PackageConfig load(const std::string& path);
};

}  // namespace hik_camera
