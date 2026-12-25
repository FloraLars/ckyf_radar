#include <cassert>
#include "trt_engine.hpp"
#include <NvInfer.h>
#include <cstring>
#include <fstream>
#include <iostream>
#include <iterator>

namespace inference {
using namespace nvinfer1;

void check_cuda(cudaError_t status) {
  if (status != cudaSuccess) std::cerr << "CUDA: " << cudaGetErrorString(status) << '\n';
  assert(status == cudaSuccess);
}

namespace {
struct Logger final : ILogger {
  void log(Severity level, const char* msg) noexcept override {
    if (level <= Severity::kWARNING) std::cerr << msg << '\n';
  }
};

Logger logger;  // TensorRT shares one logger across runtimes in this process.
}  // namespace

struct TrtEngine::Impl {
  std::unique_ptr<IRuntime> runtime;
  std::unique_ptr<ICudaEngine> engine;
  std::unique_ptr<IExecutionContext> context;
  Tensor input{}, output{};
  cudaStream_t stream{};

  ~Impl() {
    if (stream) cudaStreamSynchronize(stream);
    context.reset();
    if (input.device) cudaFree(input.device);
    if (output.device) cudaFree(output.device);
    if (stream) cudaStreamDestroy(stream);
  }
};

TrtEngine::TrtEngine(const std::string& path) : TrtEngine(path, 0) {}

TrtEngine::TrtEngine(const std::string& path, int image_size) : impl_(std::make_unique<Impl>()) {
  std::ifstream file(path, std::ios::binary);
  if (!file) std::cerr << "Cannot open " << path << std::endl;
  assert(file);
  std::vector<char> data(std::istreambuf_iterator<char>(file), {});
  assert(data.size() >= 5 && "Truncated engine");
  // Ultralytics prepends a little-endian JSON length and the JSON itself.
  uint32_t len;
  std::memcpy(&len, data.data(), sizeof(len));
  size_t offset = 0;
  if (len && len < data.size() - 4 && data[4] == '{' && data[3ULL + len] == '}')
    offset = 4ULL + len;

  auto& p = *impl_;
  check_cuda(cudaStreamCreate(&p.stream));
  p.runtime.reset(createInferRuntime(logger));
  assert((p.runtime) && "Cannot create TensorRT runtime");
  p.engine.reset(p.runtime->deserializeCudaEngine(data.data() + offset, data.size() - offset));
  if (!p.engine) {
    check_cuda(cudaGetLastError());
    std::cerr << "Cannot deserialize " << path << std::endl;
    assert(p.engine);
  }
  auto& engine = *p.engine;
  assert(engine.getNbIOTensors() == 2 && "Expected one input and one output");
  p.context.reset(engine.createExecutionContext());
  assert((p.context) && "Cannot create execution context");
  if (image_size > 0) {
    for (int i = 0; i < 2; ++i) {
      auto name = engine.getIOTensorName(i);
      if (engine.getTensorIOMode(name) == TensorIOMode::kINPUT) {
        const bool set = p.context->setInputShape(name, Dims4{1, 3, image_size, image_size});
        assert(set && "Unsupported model input size");
      }
    }
  }
  for (int i = 0; i < 2; ++i) {
    const char* name = engine.getIOTensorName(i);
    auto& t = engine.getTensorIOMode(name) == TensorIOMode::kINPUT ? p.input : p.output;
    auto type = engine.getTensorDataType(name);
    assert(!t.device && engine.getTensorFormat(name) == TensorFormat::kLINEAR &&
           engine.getTensorLocation(name) == TensorLocation::kDEVICE &&
           (type == DataType::kFLOAT || type == DataType::kHALF) && "Expected linear FP32/FP16 device tensors");
    t.name = name;
    t.fp16 = type == DataType::kHALF;
    t.bytes = t.fp16 ? 2 : 4;
    const auto dims = p.context->getTensorShape(name);
    assert(dims.nbDims > 0 && "Invalid tensor rank");
    for (int j = 0; j < dims.nbDims; ++j) {
      assert(dims.d[j] > 0 && size_t(dims.d[j]) <= SIZE_MAX / t.bytes && "Expected static tensor dimensions");
      t.shape.push_back(dims.d[j]);
      t.bytes *= dims.d[j];
    }
    check_cuda(cudaMalloc(&t.device, t.bytes));
    const bool bound = p.context->setTensorAddress(name, t.device);
    assert(bound && "Cannot bind tensor");
  }
}

TrtEngine::~TrtEngine() = default;
const Tensor& TrtEngine::input() const { return impl_->input; }
const Tensor& TrtEngine::output() const { return impl_->output; }
cudaStream_t TrtEngine::stream() const { return impl_->stream; }

void TrtEngine::infer(void* host_output, size_t bytes) {
  assert(host_output && bytes == output().bytes && "Output size mismatch");
  if (!impl_->context->enqueueV3(stream())) {
    check_cuda(cudaGetLastError());
    assert(false && "enqueueV3 failed");
  }
  check_cuda(cudaMemcpyAsync(host_output, output().device, bytes, cudaMemcpyDeviceToHost, stream()));
  check_cuda(cudaStreamSynchronize(stream()));
}

}  // namespace inference
