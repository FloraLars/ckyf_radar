#include "preprocess.hpp"
#include <iostream>

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "Usage: test_inference model.engine [...]\n";
    return 2;
  }
  int status = 0;
  for (int i = 1; i < argc; ++i) {
    try {
      inference::TrtEngine engine(argv[i]);
      for (auto* t : {&engine.input(), &engine.output()}) {
        std::cout << t->name << (t->fp16 ? " FP16" : " FP32");
        for (auto d : t->shape) std::cout << ' ' << d;
        std::cout << '\n';
      }
      inference::Preprocess prep(engine);
      prep.run(cv::Mat(1080, 1920, CV_8UC3, cv::Scalar(255, 0, 128)));
      std::vector<unsigned char> out(engine.output().bytes);
      engine.infer(out.data(), out.size());
      const auto& in = engine.input();
      cv::Mat data(3, in.shape[2] * in.shape[3], in.fp16 ? CV_16F : CV_32F);
      inference::check_cuda(cudaMemcpy(data.data, in.device, in.bytes, cudaMemcpyDeviceToHost));
      data.convertTo(data, CV_32F);
      for (int c = 0; c < 3; ++c) {
        const float expected[] = {1, 0, 128.f / 255};
        CV_Assert(cv::norm(data.row(c) - expected[c], cv::NORM_INF) < 0.001);
      }
      std::cout << argv[i] << " OK\n";
    } catch (const std::exception& e) {
      std::cerr << argv[i] << ": " << e.what() << '\n';
      status = 1;
    }
  }
  return status;
}
