#include "hik_camera/main_camera.hpp"

namespace hik_camera {

MainCamera::MainCamera(const CameraParams& params)
    : HikCamera("hik_camera_main", params, Transport::Usb) {}

}  // namespace hik_camera
