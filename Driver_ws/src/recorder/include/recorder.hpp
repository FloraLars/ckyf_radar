#pragma once

#include "pipeline_types.hpp"

namespace scheduler {

class Recorder {
 public:
  void write(const cv::Mat& image);
};

}  // namespace scheduler
