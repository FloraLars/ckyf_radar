#include "armor_logic.hpp"
#include "trt_engine.hpp"
#include <opencv2/imgproc.hpp>
#include <opencv2/dnn.hpp>

namespace radar {
struct ArmorDetector::Impl {
  inference::TrtEngine engine;
  DigitClassifier digits;
  cv::Mat output;
  Impl(const std::string& path, const std::string& digit_engine) : engine(path,192), digits(digit_engine) {
    const auto& out = engine.output();
    if (engine.input().shape != std::vector<int64_t>{1,3,192,192} ||
        out.shape.size()!=3 || out.shape[0]!=1 || out.shape[1]!=7 || out.shape[2]>INT_MAX)
      throw std::runtime_error("Expected armor [1,3,192,192] -> [1,7,N]");
    output.create(7, int(out.shape[2]), out.fp16 ? CV_16F : CV_32F);
  }
};

ArmorDetector::ArmorDetector(const std::string& engine, const std::string& digits)
    : impl_(std::make_unique<Impl>(engine,digits)) {}
ArmorDetector::~ArmorDetector() = default;

std::optional<Armor> ArmorDetector::detect(const cv::Mat& rgb, const scheduler::Box& b) {
  cv::Rect car = cv::Rect(cv::Point(int(b.x1),int(b.y1)), cv::Point(int(b.x2),int(b.y2)))
                 & cv::Rect(0,0,rgb.cols,rgb.rows);
  if (car.empty()) return {};
  auto& p = *impl_;
  Letterbox pad(car.size());
  cv::Mat image(192,192,CV_8UC3,cv::Scalar::all(114));
  cv::resize(rgb(car), image(cv::Rect(pad.left,pad.top,pad.width,pad.height)),
             {pad.width,pad.height});
  auto blob = cv::dnn::blobFromImage(image, 1./255.);
  const auto& in = p.engine.input();
  if (in.fp16) blob.convertTo(blob,CV_16F);
  inference::check_cuda(cudaMemcpyAsync(in.device, blob.data, in.bytes,
                                       cudaMemcpyHostToDevice, p.engine.stream()));
  p.engine.infer(p.output.data,p.engine.output().bytes);
  cv::Mat data = p.output;
  if (data.depth()==CV_16F) p.output.convertTo(data,CV_32F);
  std::optional<Armor> best;
  for (auto plate : decode_plates(data,car))
    consider(best,plate,p.digits.classify(rgb(plate.rect)));
  return best;
}
}  // namespace radar
