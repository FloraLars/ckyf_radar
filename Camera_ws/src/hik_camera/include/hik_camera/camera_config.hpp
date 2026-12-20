#pragma once

#include <string>
#include <vector>

namespace hik_camera {

struct CameraParams {
  std::string name;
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
  CameraParams main;
  std::vector<CameraParams> aux;
  bool aux_enabled = false;
  double prefer_main_distance_m = 1.5;
  std::vector<double> lidar_extrinsics;

  static PackageConfig load(const std::string& share_dir);
};

}  // namespace hik_camera
