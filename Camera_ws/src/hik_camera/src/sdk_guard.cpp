#include "hik_camera/sdk_guard.hpp"

#include "MvCameraControl.h"

namespace hik_camera {

std::mutex SdkGuard::mutex_;
int SdkGuard::users_ = 0;

int SdkGuard::acquire() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (users_ == 0) {
    const int ret = MV_CC_Initialize();
    if (ret != 0) {
      return ret;
    }
  }
  ++users_;
  return 0;
}

void SdkGuard::release() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (users_ <= 0) {
    return;
  }
  --users_;
  if (users_ == 0) {
    MV_CC_Finalize();
  }
}

}  // namespace hik_camera
