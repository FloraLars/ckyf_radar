#pragma once
#include <opencv2/core.hpp>
#include <memory>
#include <string>

namespace radar {
struct Digit {
  int index;  // 1,2,3,4,S,Q in training order
  float score;
};

class DigitClassifier {
 public:
  explicit DigitClassifier(const std::string& engine_path);
  ~DigitClassifier();
  Digit classify(const cv::Mat& rgb);
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace radar
