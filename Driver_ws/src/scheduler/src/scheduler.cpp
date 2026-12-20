#include "scheduler.hpp"

#include "detector.hpp"
#include "radar_ui.hpp"
#include "recorder.hpp"

#include <pthread.h>
#include <sched.h>

#include <chrono>
#include <utility>

namespace scheduler {

Scheduler::Scheduler(std::shared_ptr<Detector> detector)
    : detector_(std::move(detector)),
      ui_(std::make_unique<Ui>()),
      recorder_(std::make_unique<Recorder>()) {}

Scheduler::~Scheduler() { stop(); }

void Scheduler::apply_priority(Priority priority) {
  sched_param param{};
  param.sched_priority = static_cast<int>(priority);
  pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);
}

void Scheduler::publish_frame(std::shared_ptr<const cv::Mat> image, uint64_t seq,
                             double stamp) {
  if (image == nullptr || image->empty()) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(frame_mutex_);
    latest_frame_.image = std::move(image);
    latest_frame_.seq = seq;
    latest_frame_.stamp = stamp;
  }
  frame_cv_.notify_all();
}

bool Scheduler::wait_frame(uint64_t after_seq, double timeout_sec, Frame* frame,
                          const std::atomic<bool>& running) {
  if (frame == nullptr) {
    return false;
  }
  std::unique_lock<std::mutex> lock(frame_mutex_);
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_sec);
  const bool ok = frame_cv_.wait_until(lock, deadline, [this, after_seq, &running] {
    return !running.load() ||
           (latest_frame_.seq > after_seq && latest_frame_.image != nullptr);
  });
  if (!running.load() || !ok) {
    return false;
  }
  *frame = latest_frame_;
  return frame->image != nullptr;
}

void Scheduler::publish_result(Result result) {
  {
    std::lock_guard<std::mutex> lock(result_mutex_);
    latest_result_ = std::move(result);
  }
  result_cv_.notify_all();
}

bool Scheduler::wait_result(uint64_t after_seq, double timeout_sec, Result* result,
                           const std::atomic<bool>& running) {
  if (result == nullptr) {
    return false;
  }
  std::unique_lock<std::mutex> lock(result_mutex_);
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_sec);
  const bool ok = result_cv_.wait_until(lock, deadline, [this, after_seq, &running] {
    return !running.load() ||
           (latest_result_.frame.seq > after_seq && latest_result_.frame.image != nullptr);
  });
  if (!running.load() || !ok) {
    return false;
  }
  *result = latest_result_;
  return result->frame.image != nullptr;
}

void Scheduler::start(const PipelineFlags& flags) {
  stop();
  flags_ = flags;

  if (flags_.recognize) {
    recognize_on_ = true;
    recognize_thread_ = std::thread([this] { recognize_loop(); });
  }
  if (flags_.display) {
    display_on_ = true;
    display_thread_ = std::thread([this] { display_loop(); });
  }
  if (flags_.record) {
    record_on_ = true;
    record_thread_ = std::thread([this] { record_loop(); });
  }
}

void Scheduler::stop() {
  recognize_on_ = false;
  display_on_ = false;
  record_on_ = false;
  frame_cv_.notify_all();
  result_cv_.notify_all();
  if (recognize_thread_.joinable()) {
    recognize_thread_.join();
  }
  if (display_thread_.joinable()) {
    display_thread_.join();
  }
  if (record_thread_.joinable()) {
    record_thread_.join();
  }
}

void Scheduler::recognize_loop() {
  apply_priority(Priority::Recognize);
  uint64_t last_seq = 0;
  while (recognize_on_) {
    std::vector<Box> boxes;
    Frame frame;

    tick_global_timestamp();

    if (!wait_frame(last_seq, 0.15, &frame, recognize_on_)) {
      continue;
    }
    last_seq = frame.seq;
    if (g_timestamp_sec.load() - frame.stamp > 0.20) {
      continue;
    }
    if (detector_ == nullptr) {
      continue;
    }
    // 识别推理
    boxes = detector_->detect(*frame.image);
    tick_global_timestamp();
    if (g_timestamp_sec.load() - frame.stamp > 0.20) {
      continue;
    }

    publish_result(Result{std::move(frame), std::move(boxes)});
  }
}

void Scheduler::display_loop() {
  apply_priority(Priority::Display);
  uint64_t last_seq = 0;
  while (display_on_) {
    Frame frame;
    std::vector<Box> boxes;

    if (flags_.recognize) {
      Result result;
      if (!wait_result(last_seq, 0.15, &result, display_on_)) {
        continue;
      }
      frame = std::move(result.frame);
      boxes = std::move(result.boxes);
    } else {
      if (!wait_frame(last_seq, 0.15, &frame, display_on_)) {
        continue;
      }
    }
    last_seq = frame.seq;
    // ui显示
    ui_->post(frame, boxes);
  }
}

void Scheduler::record_loop() {
  apply_priority(Priority::Record);
  uint64_t last_seq = 0;
  while (record_on_) {
    Frame frame;
    if (!wait_frame(last_seq, 0.15, &frame, record_on_)) {
      continue;
    }
    last_seq = frame.seq;
    // 录像调用
    recorder_->write(*frame.image);
  }
}

}  // namespace scheduler
