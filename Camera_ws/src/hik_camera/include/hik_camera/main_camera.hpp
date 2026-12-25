#pragma once

#include "hik_camera/hik_camera.hpp"

namespace hik_camera {

class MainCamera : public HikCamera {
 public:
  explicit MainCamera(const CameraParams& params);
};

}  // namespace hik_camera
