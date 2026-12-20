#include "hik_camera/camera_config.hpp"
#include "projection/projector.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <iostream>

int main(int argc, char** argv) {
  if (argc != 4 || (std::string(argv[1]) != "main" && std::string(argv[1]) != "aux0" && std::string(argv[1]) != "aux1")) {
    std::cerr << "Usage: check_projection main|aux0|aux1 u v\n";
    return 2;
  }
  try {
    using ament_index_cpp::get_package_share_directory;
    auto config = hik_camera::PackageConfig::load(get_package_share_directory("hik_camera"));
    const auto& c = std::string(argv[1]) == "main" ? config.main : config.aux.at(std::string(argv[1]) == "aux0" ? 0 : 1);
    cv::Point2d pixel(std::stod(argv[2]), std::stod(argv[3]));
    if (!(pixel.x>=0 && pixel.y>=0 && pixel.x<c.width && pixel.y<c.height))
      throw std::invalid_argument("Pixel outside calibrated image");
    projection::Projector projector(get_package_share_directory("projection") +
        "/field/RMUC2026.ply", c.K, c.dist_coeffs, c.R, c.t);
    auto hit = projector.pixel_to_world(pixel);
    if (!hit) throw std::runtime_error("Ray missed field");
    std::cout << c.serial << " " << pixel << " -> " << *hit << " m\n";
  } catch (const std::exception& e) {
    std::cerr << argv[1] << ": " << e.what() << '\n';
    return 1;
  }
}
