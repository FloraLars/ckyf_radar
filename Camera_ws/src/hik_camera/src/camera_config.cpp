#include <cassert>
#include "hik_camera/camera_config.hpp"

#include <yaml-cpp/yaml.h>


namespace hik_camera {
namespace {

std::vector<double> read_doubles(const YAML::Node& node) {
  std::vector<double> values;
  if (!node || node.IsNull()) {
    return values;
  }
  if (node.IsScalar()) {
    values.push_back(node.as<double>());
    return values;
  }
  for (const auto& item : node) {
    if (item.IsSequence()) {
      auto nested = read_doubles(item);
      values.insert(values.end(), nested.begin(), nested.end());
    } else {
      values.push_back(item.as<double>());
    }
  }
  return values;
}

}  // namespace

PackageConfig PackageConfig::load(const std::string& path) {
  const auto root = YAML::LoadFile(path);
  PackageConfig config;
  auto& c = config.camera;
  const auto device = root["camera"];
  c.serial = device["serial"].as<std::string>("");
  c.width = device["width"].as<int>(0);
  c.height = device["height"].as<int>(0);
  if (device["exposure_time"]) c.exposure_time = device["exposure_time"].as<double>();
  if (device["gain"]) c.gain = device["gain"].as<double>();
  if (device["acquisition_rate"]) c.acquisition_rate = device["acquisition_rate"].as<double>();
  assert(c.width>0 && c.height>0 && c.acquisition_rate>0 && "Invalid camera dimensions or frame rate");
  const auto calibration = root["calibration"];
  if (calibration) {
    c.K = read_doubles(calibration["K"]);
    c.dist_coeffs = read_doubles(calibration["dist_coeffs"]);
    c.R = read_doubles(calibration["R"]);
    c.t = read_doubles(calibration["t"]);
  }
  if (auto sync = root["lidar_sync"]) {
    config.buffer_size = sync["buffer_size"].as<int>(0);
    config.camera_wait_ms = sync["camera_wait_ms"].as<double>(200);
    assert(config.camera_wait_ms>=0 && config.camera_wait_ms<300 &&
           "Wait must fit within the position receiver freshness window");
    config.max_time_diff_ms = sync["max_time_diff_ms"].as<double>();
    config.max_buffer_age_ms = sync["max_buffer_age_ms"].as<double>();
    assert(config.buffer_size>=1 && config.buffer_size<=1000 &&
           config.max_time_diff_ms>0 && config.max_buffer_age_ms>=config.max_time_diff_ms &&
           config.max_buffer_age_ms<=60000 && "Invalid lidar_sync settings");
  }
  return config;
}
}  // namespace hik_camera
