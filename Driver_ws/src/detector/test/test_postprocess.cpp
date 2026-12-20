#include "../src/postprocess.hpp"
#include <iostream>

int main() {
  for (int size : {640, 1280}) {
    cv::Mat raw = (cv::Mat_<float>(5, 4) <<
        size/2, size/2, 0, 0,
        size/2, size/2, 0, 0,
        size/2, size/2, 40, 40,
        size/2, size/2, 40, 40,
        0.6f, 0.9f, 0.8f, 0.1f);
    for (int type : {CV_32F, CV_16F}) {
      cv::Mat input;
      raw.convertTo(input, type);
      auto boxes = scheduler::decode_cars(input, size, {1920, 1080});
      CV_Assert(boxes.size() == 2 && boxes[0].score > 0.89f);
      CV_Assert(boxes[0].x1 == 480 && boxes[0].y1 == 270);
      CV_Assert(boxes[0].x2 == 1440 && boxes[0].y2 == 810);
      CV_Assert(boxes[1].x1 == 0 && boxes[1].y1 == 0);
    }
  }
  cv::Mat raw = cv::Mat::zeros(5, 12, CV_32F);
  CV_Assert(scheduler::decode_cars(raw, 640, {640,640}).empty());
  raw.row(1).setTo(50);
  raw.row(2).setTo(10);
  raw.row(3).setTo(10);
  raw.row(4).setTo(0.9);
  for (int i = 0; i < 12; ++i) raw.at<float>(0,i) = 20*i + 10;
  CV_Assert(scheduler::decode_cars(raw, 640, {640,640}).size() == 10);
  std::cout << "postprocess OK\n";
}
