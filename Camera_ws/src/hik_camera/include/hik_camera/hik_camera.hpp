#pragma once

#include "hik_camera/camera_config.hpp"

#include "pipeline_types.hpp"

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>

namespace hik_camera {

enum class Transport { Usb, Gige };

class HikCamera : public rclcpp::Node {
 public:
  HikCamera(const std::string& node_name, const std::string& role,
            const CameraParams& params, Transport transport);
  ~HikCamera() override;

  HikCamera(const HikCamera&) = delete;
  HikCamera& operator=(const HikCamera&) = delete;

  bool streaming() const { return grabbing_; }
  bool open();
  void close();
  bool is_open() const { return handle_ != nullptr; }
  bool start_grabbing();
  bool reconnect();
  // Poll once. On failure the output is empty.
  bool read(scheduler::Frame& output);
  void stop_grabbing();

  const CameraParams& params() const { return params_; }
  const std::string& role() const { return role_; }

 protected:
  bool convert_bayer(const uint8_t* raw, cv::Mat* rgb);

  CameraParams params_;
  std::string role_;
  Transport transport_;

 private:
  using Clock = std::chrono::steady_clock;
  int configure_device();
  bool open_by_serial();
  bool open_device(const void* device_info);

  void* handle_ = nullptr;
  bool sdk_held_ = false;
  bool grabbing_ = false;
  Clock::time_point last_frame_{};
  Clock::time_point retry_at_{};
  uint64_t seq_ = 0;
  int bayer_code_ = -1;
};

}  // namespace hik_camera
