#pragma once

#include "pipeline_types.hpp"

#include <memory>
#include <string>

namespace scheduler {

class Detector {
 public:
  Detector(std::string engine_path, int img_size);
  ~Detector();
  std::vector<Box> detect(const cv::Mat& image);
  std::vector<Box> detect(const cv::Mat& image, float min_score);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace scheduler
