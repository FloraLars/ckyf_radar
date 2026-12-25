#include "hik_camera/hik_camera.hpp"

#include "hik_camera/sdk_guard.hpp"

#include "MvCameraControl.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <mutex>
#include <thread>
#include <utility>

namespace hik_camera {
namespace {

std::string bytes_to_string(const unsigned char* raw, std::size_t max_len) {
  std::string text(reinterpret_cast<const char*>(raw), max_len);
  const auto nul = text.find('\0');
  if (nul != std::string::npos) {
    text.resize(nul);
  }
  return text;
}

std::string device_serial(const MV_CC_DEVICE_INFO& info) {
  if (info.nTLayerType == MV_USB_DEVICE) {
    return bytes_to_string(info.SpecialInfo.stUsb3VInfo.chSerialNumber,
                           sizeof(info.SpecialInfo.stUsb3VInfo.chSerialNumber));
  }
  if (info.nTLayerType == MV_GIGE_DEVICE) {
    return bytes_to_string(info.SpecialInfo.stGigEInfo.chSerialNumber,
                           sizeof(info.SpecialInfo.stGigEInfo.chSerialNumber));
  }
  return {};
}

std::string ipv4(unsigned int ip) {
  return std::to_string((ip >> 24) & 0xff) + "." +
         std::to_string((ip >> 16) & 0xff) + "." +
         std::to_string((ip >> 8) & 0xff) + "." +
         std::to_string(ip & 0xff);
}

int bayer_code_from_pixel(unsigned int pixel_format) {
  if (pixel_format == PixelType_Gvsp_BayerGB8) {
    return cv::COLOR_BayerGR2RGB;
  }
  if (pixel_format == PixelType_Gvsp_BayerRG8) {
    return cv::COLOR_BayerBG2RGB;
  }
  return -1;
}

}  // namespace

HikCamera::HikCamera(const std::string& node_name,
                     const CameraParams& params, Transport transport)
    : Node(node_name),
      params_(params),
      transport_(transport) {}

HikCamera::~HikCamera() {
  close();
  if (sdk_held_) SdkGuard::release();
}

bool HikCamera::open() {
  if (handle_ != nullptr) {
    return true;
  }
  // Keep MVS loaded across USB disconnects and failed enumeration attempts.
  if (!sdk_held_ && SdkGuard::acquire() != 0) {
    RCLCPP_ERROR(get_logger(), "MV_CC_Initialize failed");
    return false;
  }
  sdk_held_ = true;
  if (!open_by_serial()) {
    close();
    return false;
  }
  if (configure_device() != 0) {
    close();
    return false;
  }
  return true;
}

void HikCamera::close() {
  stop_grabbing();
  if (handle_ != nullptr) {
    MV_CC_CloseDevice(handle_);
    MV_CC_DestroyHandle(handle_);
    handle_ = nullptr;
  }
}

bool HikCamera::start_grabbing() {
  if (!handle_ || grabbing_) {
    return grabbing_;
  }
  // Linux MVS supports this strategy for USB, but not native MV_GIGE_DEVICE.
  // GigE uses the SDK's default OneByOne strategy.
  if (transport_ == Transport::Usb) {
    const int strategy = MV_CC_SetGrabStrategy(handle_, MV_GrabStrategy_LatestImagesOnly);
    if (static_cast<unsigned int>(strategy) == MV_E_SUPPORT) {
      RCLCPP_WARN(get_logger(), "LatestImagesOnly unsupported, using default grab strategy");
    } else if (strategy != MV_OK) {
      RCLCPP_ERROR(get_logger(), "SetGrabStrategy failed: 0x%x", strategy);
      return false;
    }
  }
  const int ret = MV_CC_StartGrabbing(handle_);
  if (ret != MV_OK) {
    RCLCPP_ERROR(get_logger(), "StartGrabbing failed: 0x%x", ret);
    return false;
  }
  last_frame_ = Clock::now();
  grabbing_ = true;
  return true;
}

void HikCamera::stop_grabbing() {
  if (grabbing_) {
    MV_CC_StopGrabbing(handle_);
    grabbing_ = false;
  }
}

bool HikCamera::reconnect() {
  if (grabbing_) {
    return true;
  }
  if (Clock::now() < retry_at_) {
    return false;
  }
  if (open() && start_grabbing()) {
    RCLCPP_INFO(get_logger(), "stream started");
    return true;
  }
  close();
  retry_at_ = Clock::now() + std::chrono::seconds(2);
  return false;
}

bool HikCamera::open_device(const void* device_info) {
  const auto* info = static_cast<const MV_CC_DEVICE_INFO*>(device_info);
  MV_CC_DEVICE_INFO local_info = *info;
  int create = MV_CC_CreateHandle(&handle_, &local_info);
  if (create != 0) {
    RCLCPP_ERROR(get_logger(), "MV_CC_CreateHandle failed: 0x%x", create);
    handle_ = nullptr;
    return false;
  }

  if (transport_ == Transport::Usb) {
    const int opened = MV_CC_OpenDevice(handle_);
    if (opened != 0) {
      RCLCPP_ERROR(get_logger(), "MV_CC_OpenDevice failed: 0x%x", opened);
      MV_CC_DestroyHandle(handle_);
      handle_ = nullptr;
      return false;
    }
    return true;
  }

  const unsigned int modes[] = {MV_ACCESS_Exclusive, MV_ACCESS_Control,
                                MV_ACCESS_ExclusiveWithSwitch};
  int opened = -1;
  for (unsigned int mode : modes) {
    opened = MV_CC_OpenDevice(handle_, mode);
    if (opened == 0) {
      break;
    }
    RCLCPP_WARN(get_logger(), "MV_CC_OpenDevice mode %u failed: 0x%x", mode,
                opened);
  }
  if (opened != 0) {
    RCLCPP_ERROR(get_logger(),
                 "open GigE camera failed (0x80000214 = UDP timeout); "
                 "check subnet, close MVS Client, and that no other host occupies it");
    MV_CC_DestroyHandle(handle_);
    handle_ = nullptr;
    return false;
  }

  const int packet_size = MV_CC_GetOptimalPacketSize(handle_);
  if (packet_size > 0) {
    MV_CC_SetIntValueEx(handle_, "GevSCPSPacketSize", packet_size);
  }
  return true;
}

bool HikCamera::open_by_serial() {
  const unsigned int layer = transport_ == Transport::Usb ? MV_USB_DEVICE
                                                          : MV_GIGE_DEVICE;

  // SDK 枚举结果由 SDK 持有，下一次枚举前先复制选中的设备信息。
  static std::mutex enumeration_mutex;
  std::unique_lock<std::mutex> guard(enumeration_mutex);
  MV_CC_DEVICE_INFO_LIST list{};
  const int ret = MV_CC_EnumDevices(layer, &list);
  if (ret != 0) {
    RCLCPP_ERROR(get_logger(), "MV_CC_EnumDevices failed: 0x%x", ret);
    return false;
  }
  if (list.nDeviceNum == 0) {
    RCLCPP_ERROR(get_logger(), "no %s Hikvision camera found",
                 transport_ == Transport::Usb ? "USB" : "GigE");
    return false;
  }

  MV_CC_DEVICE_INFO* chosen = nullptr;
  MV_CC_DEVICE_INFO* usb_fallback = nullptr;
  unsigned int usb_count = 0;
  for (unsigned int i = 0; i < list.nDeviceNum; ++i) {
    MV_CC_DEVICE_INFO* info = list.pDeviceInfo[i];
    if (info == nullptr) {
      continue;
    }
    const std::string serial = device_serial(*info);
    if (info->nTLayerType == MV_GIGE_DEVICE) {
      const auto& gige = info->SpecialInfo.stGigEInfo;
      RCLCPP_INFO(get_logger(),
                  "gige device %u serial %s ip %s nic %s occupier %s", i,
                  serial.c_str(), ipv4(gige.nCurrentIp).c_str(),
                  ipv4(gige.nNetExport).c_str(), ipv4(gige.nHostIP).c_str());
    } else {
      RCLCPP_INFO(get_logger(), "usb device %u serial %s", i, serial.c_str());
    }
    if (!params_.serial.empty() && serial == params_.serial) {
      chosen = info;
      break;
    }
    if (params_.serial.empty() && transport_ == Transport::Usb &&
        info->nTLayerType == MV_USB_DEVICE) {
      ++usb_count;
      if (usb_fallback == nullptr) {
        usb_fallback = info;
      }
    }
  }

  if (chosen == nullptr && transport_ == Transport::Usb &&
      params_.serial.empty()) {
    if (usb_count != 1) {
      RCLCPP_ERROR(get_logger(),
                   "main serial is empty but found %u USB cameras; fill main.yaml serial",
                   usb_count);
      return false;
    }
    chosen = usb_fallback;
  }
  if (chosen == nullptr) {
    RCLCPP_ERROR(get_logger(), "serial %s not found", params_.serial.c_str());
    return false;
  }

  const auto selected = *chosen;
  guard.unlock();
  return open_device(&selected);
}

int HikCamera::configure_device() {
  MV_CC_SetEnumValue(handle_, "PixelFormat", PixelType_Gvsp_BayerGB8);
  MV_CC_SetEnumValue(handle_, "AcquisitionMode", MV_ACQ_MODE_CONTINUOUS);
  MV_CC_SetEnumValue(handle_, "TriggerMode", MV_TRIGGER_MODE_OFF);
  MV_CC_SetEnumValue(handle_, "ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF);
  MV_CC_SetEnumValue(handle_, "GainAuto", MV_GAIN_MODE_OFF);
  MV_CC_SetEnumValue(handle_, "BalanceWhiteAuto", MV_BALANCEWHITE_AUTO_CONTINUOUS);
  MV_CC_SetEnumValue(handle_, "GammaSelector", MV_GAMMA_SELECTOR_USER);
  // Some models ignore AcquisitionFrameRate unless the limiter is enabled.
  const int limiter = MV_CC_SetBoolValue(handle_, "AcquisitionFrameRateEnable", true);
  if (limiter != MV_OK)
    RCLCPP_WARN(get_logger(), "AcquisitionFrameRateEnable failed (0x%x)", limiter);
  auto set_float = [&](const char* key, double requested) {
    const int status = MV_CC_SetFloatValue(handle_, key, static_cast<float>(requested));
    if (status != MV_OK)
      RCLCPP_WARN(get_logger(), "%s=%.2f rejected (0x%x)", key, requested, status);
  };
  set_float("AcquisitionFrameRate",params_.acquisition_rate);
  set_float("ExposureTime",params_.exposure_time);
  set_float("Gain",params_.gain);
  MV_CC_SetIntValueEx(handle_, "Width", params_.width);
  MV_CC_SetIntValueEx(handle_, "Height", params_.height);

  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  MVCC_INTVALUE_EX width{};
  if (MV_CC_GetIntValueEx(handle_, "Width", &width) != 0 ||
      width.nCurValue != params_.width) {
    RCLCPP_ERROR(get_logger(),
                 "Camera width %ld does not match the configuration width %d",
                 static_cast<long>(width.nCurValue), params_.width);
    return 1;
  }
  MVCC_INTVALUE_EX height{};
  if (MV_CC_GetIntValueEx(handle_, "Height", &height) != 0 ||
      height.nCurValue != params_.height) {
    RCLCPP_ERROR(get_logger(),
                 "Camera height %ld does not match the configuration height %d",
                 static_cast<long>(height.nCurValue), params_.height);
    return 1;
  }

  MVCC_ENUMVALUE pixel{};
  if (MV_CC_GetEnumValue(handle_, "PixelFormat", &pixel) != 0) {
    RCLCPP_ERROR(get_logger(), "Get PixelFormat failed");
    return 1;
  }
  int code = bayer_code_from_pixel(pixel.nCurValue);
  if (code < 0) {
    MV_CC_SetEnumValue(handle_, "PixelFormat", PixelType_Gvsp_BayerRG8);
    if (MV_CC_GetEnumValue(handle_, "PixelFormat", &pixel) != 0) {
      RCLCPP_ERROR(get_logger(), "Get PixelFormat failed after BayerRG8 fallback");
      return 1;
    }
    code = bayer_code_from_pixel(pixel.nCurValue);
  }
  if (code < 0) {
    RCLCPP_ERROR(get_logger(),
                 "Camera pixel format %u is not BayerGB8 or BayerRG8",
                 pixel.nCurValue);
    return 1;
  }
  for (const char* key : {"ExposureTime","Gain","ResultingFrameRate"}) {
    MVCC_FLOATVALUE value{};
    if (MV_CC_GetFloatValue(handle_,key,&value)==MV_OK)
      RCLCPP_INFO(get_logger(),"%s=%.2f",key,value.fCurValue);
  }
  bayer_code_ = code;
  RCLCPP_INFO(get_logger(), "pixel format %u", pixel.nCurValue);
  return 0;
}

bool HikCamera::convert_bayer(const uint8_t* raw, cv::Mat* rgb) {
  if (raw == nullptr || rgb == nullptr || bayer_code_ < 0) {
    return false;
  }
  const cv::Mat bayer(params_.height, params_.width, CV_8UC1,
                      const_cast<uint8_t*>(raw));
  // Sample the sensor data before demosaicing, without copying the frame.
  if (seq_ % 30 == 0) {
    unsigned sum = 0, peak = 0, count = 0;
    for (int y = 0; y < bayer.rows; y += 31) {
      auto row = bayer.ptr<uint8_t>(y);
      for (int x = 0; x < bayer.cols; x += 31) {
        const unsigned value = row[x];
        sum += value;
        peak = std::max(peak, value);
        ++count;
      }
    }
    const double mean = double(sum) / count;
    if (mean < 1 && peak < 16)
      RCLCPP_WARN(get_logger(), "Nearly black Bayer frame (mean=%.2f peak=%u). Check lens cap, aperture and lighting.", mean, peak);
    else if (seq_ == 0)
      RCLCPP_INFO(get_logger(), "First Bayer frame mean=%.2f peak=%u", mean, peak);
  }
  cv::cvtColor(bayer, *rgb, bayer_code_);
  return !rgb->empty();
}

bool HikCamera::read(radar::Frame& output) {
  output = {};
  if (!grabbing_) {
    return false;
  }
  MV_FRAME_OUT frame{};
  const int ret = MV_CC_GetImageBuffer(handle_, &frame, 0);
  if (ret != MV_OK) {
    if (Clock::now() - last_frame_ >= std::chrono::seconds(2)) {
      RCLCPP_WARN(get_logger(), "no frames for 2 s (0x%x), reconnecting", ret);
      close();
      retry_at_ = Clock::now() + std::chrono::seconds(2);
    }
    return false;
  }

  int release_status = MV_OK;
  auto release = [&](MV_FRAME_OUT* buffer) {
    release_status = MV_CC_FreeImageBuffer(handle_, buffer);
  };
  std::unique_ptr<MV_FRAME_OUT, decltype(release)> loan(&frame, release);
  const double stamp = get_clock()->now().seconds();
  const auto& info = frame.stFrameInfo;
  auto rgb = std::make_shared<cv::Mat>();
  bool valid = false;
  if (frame.pBufAddr && info.nWidth == params_.width &&
      info.nHeight == params_.height &&
      info.nFrameLen >= static_cast<size_t>(info.nWidth) * info.nHeight &&
      bayer_code_from_pixel(info.enPixelType) == bayer_code_) {
    valid = convert_bayer(frame.pBufAddr, rgb.get());
  }
  loan.reset();
  if (!valid || release_status != MV_OK) {
    RCLCPP_ERROR(get_logger(), "invalid frame or buffer release error 0x%x", release_status);
    close();
    retry_at_ = Clock::now() + std::chrono::seconds(2);
    return false;
  }
  last_frame_ = Clock::now();
  output = {std::move(rgb), ++seq_, stamp};
  return true;
}

}  // namespace hik_camera
