#include "hik_camera/aux_camera.hpp"

namespace hik_camera {

AuxCamera::AuxCamera(int index, const CameraParams& params)
    : HikCamera("hik_camera_aux" + std::to_string(index),
                "aux" + std::to_string(index), params, Transport::Gige) {}

}  // namespace hik_camera
