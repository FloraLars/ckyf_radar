#include <cassert>
#include "../src/digit_logic.hpp"
int main() {
  cv::Mat img(80,100,CV_8UC3,cv::Scalar::all(255));
  auto roi = img(cv::Rect(8,5,64,31));
  roi.setTo(cv::Scalar(255,0,128));
  auto input = radar::digit_input(roi);
  assert(std::abs(input.at<float>(0,0) + .485f/.229f) < 1e-5);
  assert(std::abs(input.at<float>(0,2048) - .515f/.229f) < 1e-5);
  assert(std::abs(input.at<float>(2,2048) - (128.f/255-.406f)/.225f) < 1e-5);
  for (int type : {CV_16F, CV_32F}) {
    cv::Mat out(1,6,CV_32F,cv::Scalar(1000));
    out.at<float>(0,4) = 1002;
    out.convertTo(out,type);
    auto d = radar::decode_digit(out);
    assert(d.index == 4 && std::abs(d.score - 1./(1+5*std::exp(-2.))) < 1e-5);
  }
}
