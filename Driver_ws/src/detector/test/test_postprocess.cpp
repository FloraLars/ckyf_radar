#include <cassert>
#include "../src/postprocess.hpp"
#include "../src/inference_breakpoint.hpp"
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
      auto boxes = radar::decode_cars(input, size, {1920, 1080});
      assert(boxes.size() == 2 && boxes[0].score > 0.89f);
      assert(boxes[0].x1 == 480 && boxes[0].y1 == 270);
      assert(boxes[0].x2 == 1440 && boxes[0].y2 == 810);
      assert(boxes[1].x1 == 0 && boxes[1].y1 == 0);
    }
  }
  cv::Mat raw = cv::Mat::zeros(5, 12, CV_32F);
  assert(radar::decode_cars(raw, 640, {640,640}).empty());
  raw.row(1).setTo(50);
  raw.row(2).setTo(10);
  raw.row(3).setTo(10);
  raw.row(4).setTo(0.9);
  for (int i = 0; i < 12; ++i) raw.at<float>(0,i) = 20*i + 10;
  assert(radar::decode_cars(raw, 640, {640,640}).size() == 10);
  cv::Mat padded = (cv::Mat_<float>(5,2) << 640,20,640,20,72,10,48,10,0.8,0.95);
  auto near = radar::decode_cars(padded,1280,{5472,3648},0.1f,{568,592,144,96});
  assert(near.size()==1 && near[0].x1==1368 && near[0].x2==4104 &&
            near[0].y1==912 && near[0].y2==2736);
  // Inspection must not draw on the frame shared with tracking and calibration.
  cv::Mat original = cv::Mat::zeros(300,450,CV_8UC3);
  cv::Mat input = cv::Mat::zeros(1280,1280,CV_8UC3);
  cv::Mat fp16;
  padded.convertTo(fp16,CV_16F);
  auto content = cv::Rect(568,592,144,96);
  auto boxes = radar::decode_cars(fp16,1280,original.size(),0.1f,content);
  auto panel = radar::inference_breakpoint(original,input,fp16,content,boxes,0.1f);
  assert(!panel.empty() && cv::norm(original)==0 && cv::norm(input)==0);
  assert(!radar::inference_breakpoint(original,input,raw,content,{},1.f).empty());
  std::cout << "postprocess OK\n";
}
