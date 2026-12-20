#include "armor_detector.hpp"
#include "detector.hpp"
#include "digit_classifier.hpp"
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <iostream>

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "Usage: test_models models_dir [frame.png ...]\n";
    return 2;
  }
  try {
    const std::string root = argv[1];
    const auto digit = root + "/digit/digit.engine";
    {
      radar::DigitClassifier classifier(digit);
      for (int blue : {0,255}) {
        auto d = classifier.classify(cv::Mat(64,64,CV_8UC3,cv::Scalar(0,0,blue)));
        std::cout << "digit RGB(0,0," << blue << ") index=" << d.index
                  << " probability=" << d.score << std::endl;
        // Reference probabilities from digit.onnx with ONNX Runtime CPU.
        float expected = blue ? 0.9999031f : 0.9999356f;
        CV_Assert(d.index == 5 && std::abs(d.score - expected) < 0.00005f);
      }
    }
    radar::ArmorDetector armor(root + "/armor/armor_best.engine", digit);
    cv::Mat blank = cv::Mat::zeros(192,192,CV_8UC3);
    CV_Assert(!armor.detect(blank,{0,0,192,192}));
    std::cout << "armor blank OK" << std::endl;
    for (int size : {1280,640}) {
      scheduler::Detector cars(root + "/car/car_" + std::to_string(size) + ".engine", size);
      cars.detect(blank);
      std::cout << "car " << size << " OK" << std::endl;
      for (int i=2; i<argc; ++i) {
        cv::Mat rgb = cv::imread(argv[i]);
        CV_Assert(!rgb.empty());
        cv::cvtColor(rgb,rgb,cv::COLOR_BGR2RGB);
        auto boxes = cars.detect(rgb);
        std::cout << argv[i] << " vehicles=" << boxes.size();
        for (const auto& box : boxes) {
          auto result = armor.detect(rgb,box);
          if (result) std::cout << " " << result->label() << "(" << result->score << ")";
        }
        std::cout << std::endl;
      }
    }
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
