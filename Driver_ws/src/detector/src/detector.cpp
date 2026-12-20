#include "detector.hpp"
#include "postprocess.hpp"
#include "preprocess.hpp"

namespace scheduler {

struct Detector::Impl {
  inference::TrtEngine engine;
  inference::Preprocess preprocess;
  cv::Mat output;
  int size;

  Impl(const std::string& path, int img_size)
      : engine(path, img_size), preprocess(engine), size(img_size) {
    const auto& input = engine.input().shape;
    const auto& out = engine.output();
    if (input[2] != size || input[3] != size)
      throw std::invalid_argument("Vehicle model input size mismatch");
    if (out.shape.size() != 3 || out.shape[0] != 1 || out.shape[1] != 5 ||
        out.shape[2] > INT_MAX)
      throw std::invalid_argument("Expected single-class YOLO output [1,5,N]");
    output.create(5, static_cast<int>(out.shape[2]), out.fp16 ? CV_16F : CV_32F);
  }
};

Detector::Detector(std::string path, int size)
    : impl_(std::make_unique<Impl>(path, size)) {}
Detector::~Detector() = default;

std::vector<Box> Detector::detect(const cv::Mat& image) {
  return detect(image, 0.3f);
}

std::vector<Box> Detector::detect(const cv::Mat& image, float min_score) {
  auto& p = *impl_;
  p.preprocess.run(image);
  p.engine.infer(p.output.data, p.output.total() * p.output.elemSize());
  return decode_cars(p.output, p.size, image.size(), min_score);
}

}  // namespace scheduler
