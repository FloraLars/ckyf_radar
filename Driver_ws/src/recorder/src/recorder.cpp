#include "recorder.hpp"

namespace scheduler {

void Recorder::write(const cv::Mat& image) {
  (void)image;
  // TODO: 编码原图。返回前用完 image，或在这里 clone 再异步压。
}

}  // namespace scheduler
