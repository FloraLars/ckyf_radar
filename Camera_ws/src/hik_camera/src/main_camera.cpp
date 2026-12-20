#include "hik_camera/main_camera.hpp"

namespace hik_camera {

MainCamera::MainCamera(const CameraParams& params,
                       std::vector<double> lidar_extrinsics)
    : HikCamera("hik_camera_main", "main", params, Transport::Usb),
      lidar_extrinsics_(std::move(lidar_extrinsics)) {}

}  // namespace hik_camera
