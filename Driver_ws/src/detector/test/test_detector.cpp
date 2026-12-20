#include "detector.hpp"
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <iostream>

int main(int argc, char** argv) {
  if (argc != 4) {
    std::cerr << "Usage: test_detector model.engine input_size image\n";
    return 2;
  }
  try {
    cv::Mat rgb = cv::imread(argv[3]);
    if (rgb.empty()) throw std::runtime_error("Cannot load image");
    cv::cvtColor(rgb, rgb, cv::COLOR_BGR2RGB);
    scheduler::Detector detector(argv[1], std::stoi(argv[2]));
    auto boxes = detector.detect(rgb);
    std::cout << boxes.size() << " vehicles (x1 y1 x2 y2 score)\n";
    for (const auto& b : boxes)
      std::cout << b.x1 << ' ' << b.y1 << ' ' << b.x2 << ' ' << b.y2 << ' ' << b.score << '\n';
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
