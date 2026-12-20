#include "digit_logic.hpp"
#include "trt_engine.hpp"

namespace radar {
struct DigitClassifier::Impl {
  inference::TrtEngine engine;
  cv::Mat logits;

  explicit Impl(const std::string& path) : engine(path, 64) {
    if (engine.input().shape != std::vector<int64_t>{1,3,64,64} ||
        engine.output().shape != std::vector<int64_t>{1,6})
      throw std::invalid_argument("Expected digit input [1,3,64,64] and logits [1,6]");
    logits.create(1, 6, engine.output().fp16 ? CV_16F : CV_32F);
  }
};

DigitClassifier::DigitClassifier(const std::string& path) : impl_(std::make_unique<Impl>(path)) {}
DigitClassifier::~DigitClassifier() = default;

Digit DigitClassifier::classify(const cv::Mat& rgb) {
  auto& engine = impl_->engine;
  auto blob = digit_input(rgb);
  const auto& in = engine.input();
  if (in.fp16) blob.convertTo(blob, CV_16F);
  inference::check_cuda(cudaMemcpyAsync(in.device, blob.data, in.bytes,
                                       cudaMemcpyHostToDevice, engine.stream()));
  engine.infer(impl_->logits.data, engine.output().bytes);
  return decode_digit(impl_->logits);
}
}  // namespace radar
