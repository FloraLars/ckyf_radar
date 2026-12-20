#pragma once
#include "trt_engine.hpp"
#include <opencv2/core.hpp>

namespace inference {
class Preprocess {
 public:
  explicit Preprocess(TrtEngine& engine);
  ~Preprocess() { cudaFree(rgb_); }
  Preprocess(const Preprocess&) = delete;
  Preprocess& operator=(const Preprocess&) = delete;
  void run(const cv::Mat& rgb);

 private:
  TrtEngine& engine_;
  cv::Mat resized_;
  unsigned char* rgb_ = nullptr;
};
}  // namespace inference
