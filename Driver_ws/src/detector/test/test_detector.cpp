#include <cassert>
#include "detector.hpp"
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <iostream>

int main(int argc, char** argv) {
  assert(argc>=4 && argc<=6 && "test_detector model.engine size image [comparison.png] [near]");
  cv::Mat rgb = cv::imread(argv[3]);
  assert(!rgb.empty() && "Cannot load image");
  cv::cvtColor(rgb, rgb, cv::COLOR_BGR2RGB);
  radar::Detector detector(argv[1], std::stoi(argv[2]));
  cv::Mat view;
  const int size = std::stoi(argv[2]);
  const bool near = argc==6 && std::string(argv[5])=="near";
  auto boxes = detector.detect(rgb, size==1280 ? 0.1f : 0.3f, near, argc>=5 ? &view : nullptr);
  if (!view.empty()) {
    cv::cvtColor(view,view,cv::COLOR_RGB2BGR);
    const bool saved = cv::imwrite(argv[4],view);
    assert(saved);
  }
  std::cout << boxes.size() << " vehicles (x1 y1 x2 y2 score)\n";
  for (const auto& b : boxes)
    std::cout << b.x1 << ' ' << b.y1 << ' ' << b.x2 << ' ' << b.y2 << ' ' << b.score << '\n';
}
