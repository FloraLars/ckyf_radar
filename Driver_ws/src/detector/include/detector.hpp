#pragma once

#include "pipeline_types.hpp"
#include <vector>

#include <memory>
#include <string>

namespace radar {

class Detector {
 public:
  Detector(std::string engine_path, int img_size);
  ~Detector();
  std::vector<Box> detect(const cv::Mat& image);
  std::vector<Box> detect(const cv::Mat& image, float min_score, bool close_range = false,
                          cv::Mat* comparison = nullptr);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace radar
