#pragma once
#include "pipeline_types.hpp"
#include <vector>
#include <algorithm>
#include <cmath>

namespace radar {

// Single-class YOLO, rows are cx, cy, w, h, score in resized image space.
inline std::vector<Box> decode_cars(const cv::Mat& raw, int size, cv::Size image, float min_score = 0.3f, cv::Rect content = {}) {
  cv::Mat data = raw;
  if (raw.depth() == CV_16F) raw.convertTo(data, CV_32F);
  if (content.empty()) content = {0,0,size,size};
  const float sx = float(image.width) / content.width, sy = float(image.height) / content.height;
  std::vector<Box> candidates;
  for (int i = 0; i < data.cols; ++i) {
    const float score = data.at<float>(4, i);
    if (!(score > min_score && score <= 1.f)) continue;
    const float x = data.at<float>(0, i) - content.x, y = data.at<float>(1, i) - content.y;
    const float w = data.at<float>(2, i), h = data.at<float>(3, i);
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(w) || !std::isfinite(h))
      continue;
    Box box{std::max(0.f, (x - w/2) * sx), std::max(0.f, (y - h/2) * sy),
            std::min(float(image.width), (x + w/2) * sx),
            std::min(float(image.height), (y + h/2) * sy), score};
    if (box.x1 < box.x2 && box.y1 < box.y2) candidates.push_back(box);
  }

  std::sort(candidates.begin(), candidates.end(),
            [](const Box& a, const Box& b) { return a.score > b.score; });
  std::vector<Box> kept;
  for (const auto& a : candidates) {
    auto overlaps = [&](const Box& b) {
      float w = std::max(0.f, std::min(a.x2,b.x2) - std::max(a.x1,b.x1));
      float h = std::max(0.f, std::min(a.y2,b.y2) - std::max(a.y1,b.y1));
      float area = (a.x2-a.x1)*(a.y2-a.y1) + (b.x2-b.x1)*(b.y2-b.y1);
      return w*h > 0.5f * (area - w*h);
    };
    if (!std::any_of(kept.begin(), kept.end(), overlaps)) kept.push_back(a);
    if (kept.size() == 10) break;
  }
  return kept;
}

}  // namespace radar
