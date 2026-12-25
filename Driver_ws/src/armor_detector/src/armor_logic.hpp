#pragma once
#include <cassert>
#include "armor_detector.hpp"
#include "digit_classifier.hpp"
#include <algorithm>
#include <cmath>
#include <tuple>

namespace radar {
struct Plate {
  cv::Rect rect;
  int color;
  float score;
};

struct Letterbox {
  float scale;
  int left, top, width, height;
  explicit Letterbox(cv::Size s) {
    scale = 192.f / std::max(s.width, s.height);
    width = std::max(1, cvRound(s.width * scale));
    height = std::max(1, cvRound(s.height * scale));
    left = (192-width)/2;
    top = (192-height)/2;
  }
};

inline std::vector<Plate> decode_plates(const cv::Mat& data, cv::Rect car) {
  assert(data.type() == CV_32F && data.rows == 7 && !car.empty());
  Letterbox pad(car.size());
  std::vector<Plate> plates, kept;
  for (int i=0; i<data.cols; ++i) {
    auto at = [&](int row) { return data.at<float>(row,i); };
    int color = 0;
    for (int c=1; c<3; ++c) if (at(4+c) > at(4+color)) color = c;
    float score = at(4+color);
    if (!(score > 0.4f && score <= 1.f && at(2)>0 && at(3)>0)) continue;
    auto pixel = [&](float v, int offset, int bound) {
      return int(std::clamp((v-offset)/pad.scale, 0.f, float(bound)));
    };
    if (!std::isfinite(at(0)) || !std::isfinite(at(1)) ||
        !std::isfinite(at(2)) || !std::isfinite(at(3))) continue;
    int x = pixel(at(0)-at(2)/2,pad.left,car.width);
    int y = pixel(at(1)-at(3)/2,pad.top,car.height);
    int right = pixel(at(0)+at(2)/2,pad.left,car.width);
    int bottom = pixel(at(1)+at(3)/2,pad.top,car.height);
    if (right>x && bottom>y)
      plates.push_back({{car.x+x,car.y+y,right-x,bottom-y},color,score});
  }
  std::sort(plates.begin(), plates.end(), [](auto a, auto b){return a.score>b.score;});
  for (auto p : plates) {
    bool duplicate = false;
    for (auto q : kept) {
      int area = (p.rect & q.rect).area();
      if (p.color == q.color && area > 0.4f*(p.rect.area()+q.rect.area()-area))
        duplicate = true;
    }
    if (!duplicate) kept.push_back(p);
    if (kept.size()==4) break;
  }
  return kept;
}

inline void consider(std::optional<Armor>& best, Plate p, Digit d) {
  float score = 0.7f*d.score + 0.3f*p.score;
  if (d.index < 0 || d.index >= 5 || !(d.score >= 0.30f && score >= 0.55f)) return;
  Armor a{p.rect, (2-p.color)*5+d.index, score, d.score, p.score};
  auto rank = [](const Armor& v) {
    return std::make_tuple(v.score,v.digit_score,v.armor_score,-v.rect.x,-v.rect.y);
  };
  if (!best || rank(a)>rank(*best)) best = a;
}
}  // namespace radar
