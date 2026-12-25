#pragma once

#include <cuda_runtime_api.h>
#include <memory>
#include <cstdint>
#include <string>
#include <vector>

namespace inference {

struct Tensor {
  std::string name;
  std::vector<int64_t> shape;
  bool fp16;
  size_t bytes;
  void* device;
};

// One fixed-shape input and output. Buffers belong to the engine.
class TrtEngine {
 public:
  explicit TrtEngine(const std::string& path);
  TrtEngine(const std::string& path, int image_size);
  ~TrtEngine();
  const Tensor& input() const;
  const Tensor& output() const;
  cudaStream_t stream() const;
  void infer(void* host_output, size_t bytes);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

void check_cuda(cudaError_t status);

}  // namespace inference
