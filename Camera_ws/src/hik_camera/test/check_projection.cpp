#include <cassert>
#include "hik_camera/camera_config.hpp"
#include "projection/projector.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <iostream>

int main(int argc, char** argv) {
  if (argc != 4 || (std::string(argv[1]) != "main" && std::string(argv[1]) != "aux0" && std::string(argv[1]) != "aux1")) {
    std::cerr << "Usage: check_projection main|aux0|aux1 u v\n";
    return 2;
  }
  using ament_index_cpp::get_package_share_directory;
  const auto c = hik_camera::PackageConfig::load(
      get_package_share_directory("hik_camera") + "/config/" + argv[1] + ".yaml").camera;
  cv::Point2d pixel(std::stod(argv[2]), std::stod(argv[3]));
  assert((pixel.x>=0 && pixel.y>=0 && pixel.x<c.width && pixel.y<c.height) && "Pixel outside calibrated image");
  projection::Projector projector(get_package_share_directory("projection") +
      "/field/RMUC2026.ply", c.K, c.dist_coeffs, c.R, c.t);
  auto hit = projector.pixel_to_world(pixel);
  if (!hit) { std::cerr << "Ray missed field\n"; return 1; }
  std::cout << c.serial << " " << pixel << " -> " << *hit << " m\n";
}
