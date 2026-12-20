#pragma once

#include "pipeline_types.hpp"

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace scheduler {

class Detector;
class Ui;
class Recorder;

struct PipelineFlags {
  bool recognize = true;
  bool display = true;
  bool record = false;
};

class Scheduler {
 public:
  Scheduler(std::shared_ptr<Detector> detector);
  ~Scheduler();
  Scheduler(const Scheduler&) = delete;
  Scheduler& operator=(const Scheduler&) = delete;

  void start(const PipelineFlags& flags);
  void stop();

  void publish_frame(std::shared_ptr<const cv::Mat> image, uint64_t seq, double stamp);

 private:
  enum class Priority {
    Recognize = 80,
    Display = 50,
    Record = 20,
  };

  void apply_priority(Priority priority);
  void recognize_loop();
  void display_loop();
  void record_loop();
  void publish_result(Result result);
  bool wait_frame(uint64_t after_seq, double timeout_sec, Frame* frame,
                  const std::atomic<bool>& running);
  bool wait_result(uint64_t after_seq, double timeout_sec, Result* result,
                   const std::atomic<bool>& running);

  PipelineFlags flags_{};

  std::shared_ptr<Detector> detector_;
  std::unique_ptr<Ui> ui_;
  std::unique_ptr<Recorder> recorder_;

  std::atomic<bool> recognize_on_{false};
  std::atomic<bool> display_on_{false};
  std::atomic<bool> record_on_{false};
  std::thread recognize_thread_;
  std::thread display_thread_;
  std::thread record_thread_;

  std::mutex frame_mutex_;
  std::condition_variable frame_cv_;
  Frame latest_frame_;

  std::mutex result_mutex_;
  std::condition_variable result_cv_;
  Result latest_result_;
};

}  // namespace scheduler
