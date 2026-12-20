#pragma once

#include "hik_camera/hik_camera.hpp"

namespace hik_camera {

class AuxCamera : public HikCamera {
 public:
  AuxCamera(int index, const CameraParams& params);
};

}  // namespace hik_camera
