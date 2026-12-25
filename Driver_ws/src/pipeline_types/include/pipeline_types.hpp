#pragma once

#include <opencv2/core.hpp>

#include <cstdint>
#include <memory>

namespace radar {

struct Frame {
  std::shared_ptr<const cv::Mat> image;
  uint64_t seq = 0;
  double stamp = 0.0;
};

struct Box {
  float x1 = 0.0f;
  float y1 = 0.0f;
  float x2 = 0.0f;
  float y2 = 0.0f;
  float score = 0.0f;
};

}  // namespace radar
