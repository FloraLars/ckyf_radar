#include <cassert>
#include "preprocess.hpp"
#include <cuda_fp16.h>
#include <opencv2/imgproc.hpp>

namespace inference {
template<class T>
__global__ void hwc_to_chw(const unsigned char* rgb, T* dst, int pixels) {
  int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= pixels) return;
  for (int c = 0; c < 3; ++c)
    dst[c * pixels + i] = rgb[3 * i + c] / 255.0f;
}

Preprocess::Preprocess(TrtEngine& engine) : engine_(engine) {
  const auto& s = engine.input().shape;
  assert(s.size()==4 && s[0]==1 && s[1]==3 && s[2]*s[3]<=INT_MAX/3 && "Expected [1,3,H,W]");
  resized_.create(s[2], s[3], CV_8UC3);
  check_cuda(cudaMalloc(&rgb_, resized_.total() * 3));
}

cv::Rect Preprocess::run(const cv::Mat& rgb, bool close_range) {
  assert(!rgb.empty() && rgb.type() == CV_8UC3);
  cv::Rect content(0,0,resized_.cols,resized_.rows);
  if (close_range) {
    // Lab mode: reduce apparent vehicle size for the long-range detector.
    const double scale = 144.0 / std::max(rgb.cols, rgb.rows);
    const int w = std::max(1, cvRound(rgb.cols * scale));
    const int h = std::max(1, cvRound(rgb.rows * scale));
    content = {(resized_.cols-w)/2,(resized_.rows-h)/2,w,h};
    resized_.setTo(cv::Scalar::all(114));
    cv::resize(rgb, resized_(content), content.size(), 0, 0, cv::INTER_AREA);
  } else {
    cv::resize(rgb, resized_, resized_.size(), 0, 0, cv::INTER_LINEAR);
  }
  auto stream = engine_.stream();
  int n = resized_.total();
  check_cuda(cudaMemcpyAsync(rgb_, resized_.data, 3 * n, cudaMemcpyHostToDevice, stream));
  const auto& input = engine_.input();
  if (input.fp16)
    hwc_to_chw<<<(n+255)/256, 256, 0, stream>>>(rgb_, static_cast<half*>(input.device), n);
  else
    hwc_to_chw<<<(n+255)/256, 256, 0, stream>>>(rgb_, static_cast<float*>(input.device), n);
  check_cuda(cudaGetLastError());
  return content;
}
}  // namespace inference
