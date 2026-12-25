#pragma once
#include "pipeline_types.hpp"
#include <optional>
#include <string>

namespace radar {
struct Armor {
  cv::Rect rect;  // original frame
  int class_id;   // B1..B7, R1..R7, G1..G7 in groups of five
  float score, digit_score, armor_score;
  std::string label() const {
    return std::string(1, "BRG"[class_id / 5]) + "12347"[class_id % 5];
  }
};

class ArmorDetector {
 public:
  ArmorDetector(const std::string& engine, const std::string& digits);
  ~ArmorDetector();
  double last_digit_ms() const;
  std::optional<Armor> detect(const cv::Mat& rgb, const radar::Box& car);
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace radar
