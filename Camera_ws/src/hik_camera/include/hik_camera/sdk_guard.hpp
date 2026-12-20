#pragma once

#include <mutex>

namespace hik_camera {

class SdkGuard {
 public:
  static int acquire();
  static void release();

 private:
  static std::mutex mutex_;
  static int users_;
};

}  // namespace hik_camera
