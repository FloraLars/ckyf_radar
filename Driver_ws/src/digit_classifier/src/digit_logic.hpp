#pragma once
#include <cassert>
#include "digit_classifier.hpp"
#include <opencv2/imgproc.hpp>

namespace radar {
inline cv::Mat digit_input(const cv::Mat& rgb) {
  assert(!rgb.empty() && rgb.type() == CV_8UC3);
  int side = std::max(rgb.rows, rgb.cols);
  int dx = side - rgb.cols, dy = side - rgb.rows;
  cv::Mat square, resized;
  cv::copyMakeBorder(rgb, square, dy/2, dy-dy/2, dx/2, dx-dx/2,
                     cv::BORDER_CONSTANT | cv::BORDER_ISOLATED);
  cv::resize(square, resized, {64,64});
  cv::Mat blob(3, 64*64, CV_32F);
  constexpr float mean[] = {0.485f,0.456f,0.406f}, stddev[] = {0.229f,0.224f,0.225f};
  for (int c=0; c<3; ++c) {
    float* plane = blob.ptr<float>(c);
    for (int i=0; i<64*64; ++i)
      plane[i] = (resized.data[3*i+c]/255.f - mean[c]) / stddev[c];
  }
  return blob;
}

inline Digit decode_digit(const cv::Mat& output) {
  cv::Mat logits;
  output.reshape(1,1).convertTo(logits, CV_32F);
  assert(logits.total() == 6 && cv::checkRange(logits));
  double peak;
  cv::Point best;
  cv::minMaxLoc(logits, nullptr, &peak, nullptr, &best);
  cv::Mat exp;
  cv::exp(logits - peak, exp);
  return {best.x, float(1. / cv::sum(exp)[0])};
}
}  // namespace radar
