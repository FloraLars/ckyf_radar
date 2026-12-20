#pragma once

#include "hik_camera/hik_camera.hpp"

#include <vector>

namespace hik_camera {

class MainCamera : public HikCamera {
 public:
  MainCamera(const CameraParams& params, std::vector<double> lidar_extrinsics);

  const std::vector<double>& lidar_extrinsics() const { return lidar_extrinsics_; }

 private:
  std::vector<double> lidar_extrinsics_;
};

}  // namespace hik_camera
