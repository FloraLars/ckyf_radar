#include "hik_camera/camera_config.hpp"

#include <yaml-cpp/yaml.h>

#include <stdexcept>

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

CameraParams read_camera_params(const YAML::Node& node, CameraParams defaults) {
  if (!node || node.IsNull()) {
    return defaults;
  }
  if (node["name"]) {
    defaults.name = node["name"].as<std::string>();
  }
  if (node["serial"]) {
    defaults.serial = node["serial"].as<std::string>();
  }
  if (node["width"]) {
    defaults.width = node["width"].as<int>();
  }
  if (node["height"]) {
    defaults.height = node["height"].as<int>();
  }
  if (node["exposure_time"]) {
    defaults.exposure_time = node["exposure_time"].as<double>();
  }
  if (node["gain"]) {
    defaults.gain = node["gain"].as<double>();
  }
  if (node["acquisition_rate"]) {
    defaults.acquisition_rate = node["acquisition_rate"].as<double>();
  }
  if (node["K"]) {
    defaults.K = read_doubles(node["K"]);
  }
  if (node["dist_coeffs"]) {
    defaults.dist_coeffs = read_doubles(node["dist_coeffs"]);
  }
  if (node["R"]) {
    defaults.R = read_doubles(node["R"]);
  }
  if (node["t"]) {
    defaults.t = read_doubles(node["t"]);
  }
  return defaults;
}

}  // namespace

PackageConfig PackageConfig::load(const std::string& share_dir) {
  const YAML::Node device = YAML::LoadFile(share_dir + "/config/device.yaml");
  const YAML::Node cameras = YAML::LoadFile(share_dir + "/config/cameras.yaml");

  PackageConfig config;
  CameraParams main;
  main.name = "main";
  if (device["camera"]) {
    main = read_camera_params(device["camera"], main);
  }
  if (cameras["transform"]) {
    const YAML::Node transform = cameras["transform"];
    if (transform["K"]) {
      main.K = read_doubles(transform["K"]);
    }
    if (transform["dist_coeffs"]) {
      main.dist_coeffs = read_doubles(transform["dist_coeffs"]);
    }
    if (transform["R"]) {
      main.R = read_doubles(transform["R"]);
    }
    if (transform["t"]) {
      main.t = read_doubles(transform["t"]);
    }
  }
  config.main = main;

  if (device["lidar"] && device["lidar"]["extrinsics"]) {
    config.lidar_extrinsics = read_doubles(device["lidar"]["extrinsics"]);
  }

  const YAML::Node aux_root = cameras["auxiliary_cameras"];
  if (aux_root) {
    config.aux_enabled = aux_root["enabled"] && aux_root["enabled"].as<bool>();
    if (aux_root["prefer_main_distance_m"]) {
      config.prefer_main_distance_m = aux_root["prefer_main_distance_m"].as<double>();
    }
    for (const auto& entry : aux_root["cameras"]) {
      config.aux.push_back(read_camera_params(entry, CameraParams{}));
    }
  }
  return config;
}

}  // namespace hik_camera
