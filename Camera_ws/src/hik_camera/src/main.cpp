#include "hik_camera/aux_camera.hpp"
#include "hik_camera/main_camera.hpp"
#include "preview.hpp"
#include "camera_calibration/calibration.hpp"
#include <QShortcut>
#include <QMessageBox>
#include <filesystem>
#include "detector.hpp"
#include "projection/projector.hpp"
#include "lidar_fusion/fusion.hpp"
#include "position_buffer/buffer.hpp"
#include "botsort/botsort.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <QApplication>

#include <algorithm>
#include <chrono>
#include <iostream>
#include <memory>
#include <thread>

int main(int argc, char** argv) {
  cv::setNumThreads(1);
  const auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  const std::string role = args.size() > 1 ? args[1] : "main";
  const std::string debug = args.size() > 2 ? args[2] : "dis_dug";
  if ((args.size() > 4 && args.size() != 6) || (role != "main" && role != "aux0" && role != "aux1") ||
      (debug != "on_debug" && debug != "dis_dug")) {
    std::cerr << "Usage: hik_camera_node [main|aux0|aux1] [on_debug|dis_dug] [engine_path|off] [armor.engine digit.engine]\n";
    rclcpp::shutdown();
    return 2;
  }

  const auto share = ament_index_cpp::get_package_share_directory("hik_camera");
  const auto yaml = share + "/config/cameras.yaml";
  const auto config = hik_camera::PackageConfig::load(share);
  std::shared_ptr<hik_camera::HikCamera> camera;
  if (role == "main") {
    camera = std::make_shared<hik_camera::MainCamera>(config.main, config.lidar_extrinsics);
  } else {
    const size_t index = role == "aux0" ? 0 : 1;
    if (!config.aux_enabled || index >= config.aux.size() || config.aux[index].serial.empty()) {
      std::cerr << role << " disabled or missing serial\n";
      rclcpp::shutdown();
      return 0;
    }
    camera = std::make_shared<hik_camera::AuxCamera>(index, config.aux[index]);
  }

  const std::string model = args.size() > 3 ? args[3] : "off";
  std::unique_ptr<projection::Projector> projector;
  const bool project = model != "off";
  const bool blue = camera->declare_parameter<bool>("blue",false);
  lidar_fusion::Fusion fusion;
  rclcpp::Subscription<lidar_fusion::Cloud>::SharedPtr clusters;
  rclcpp::Publisher<positions::Frame>::SharedPtr publisher;
  if (project && (role!="main" || args.size()==6))
    publisher = camera->create_publisher<positions::Frame>(positions::topic(role),1);
  if (role == "main" && project && args.size()==6) {
    clusters = camera->create_subscription<lidar_fusion::Cloud>(
        "/livox/lidar_cluster",rclcpp::SensorDataQoS().keep_last(1),
        [&](lidar_fusion::Cloud::ConstSharedPtr cloud) {
          if (!fusion.update(*cloud,camera->now().seconds()))
            RCLCPP_WARN_THROTTLE(camera->get_logger(),*camera->get_clock(),5000,
                                 "Expected FLOAT32 xyz clusters in rm_frame");
        });
  }
  std::filesystem::file_time_type modified{};
  auto reload_projection = [&] {
    if (!project) return;
    projector.reset();
    try {
      modified = std::filesystem::last_write_time(yaml);
      const auto fresh = hik_camera::PackageConfig::load(share);
      const auto& params = role == "main" ? fresh.main : fresh.aux.at(role == "aux0" ? 0 : 1);
      if (params.serial != camera->params().serial)
        throw std::runtime_error("Camera serial changed, restart required");
      const auto mesh = ament_index_cpp::get_package_share_directory("projection")
                        + "/field/RMUC2026.ply";
      projector = std::make_unique<projection::Projector>(
          mesh, params.K, params.dist_coeffs, params.R, params.t);
    } catch (const std::exception& e) {
      RCLCPP_ERROR(camera->get_logger(), "%s projection disabled for %s: %s",
                   role.c_str(), camera->params().serial.c_str(), e.what());
    }
  };
  reload_projection();
  std::unique_ptr<scheduler::Detector> detector;
  std::unique_ptr<radar::ArmorDetector> armor;
  bool armor_enabled = args.size() == 6;
  tracking::BotSort tracker;
  bool failed = false;
  std::unique_ptr<QApplication> app;
  std::unique_ptr<Preview> preview;
  if (debug == "on_debug") {
    app = std::make_unique<QApplication>(argc, argv);
    preview = std::make_unique<Preview>();
    preview->setWindowTitle(QString::fromStdString(role + " " + camera->params().serial));
    preview->resize(role == "main" ? 900 : 640, role == "main" ? 600 : 400);
    preview->setWindowTitle(preview->windowTitle() + " | C: 外参标定");
    auto* shortcut = new QShortcut(QKeySequence(Qt::Key_C),preview.get());
    shortcut->setAutoRepeat(false);
    QObject::connect(shortcut,&QShortcut::activated,preview.get(),[&] {
      auto image = preview->current_image();
      if (!image) return;
      try {
        const auto& params = camera->params();
        auto points = ament_index_cpp::get_package_share_directory("camera_calibration")
                      + "/config/keypoints.txt";
        if (calibration::open_dialog(preview.get(),*image,role,params.K,params.dist_coeffs,
                                     points,yaml)) {
          RCLCPP_INFO(camera->get_logger(), "Saved %s extrinsics to %s",role.c_str(),yaml.c_str());
          reload_projection();
        }
      } catch (const std::exception& e) {
        QMessageBox::warning(preview.get(),"标定失败",e.what());
      }
      tracker.reset();
    });
    preview->show();
  }

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(camera);
  using Clock = std::chrono::steady_clock;
  Clock::time_point next_log{};
  RCLCPP_INFO(camera->get_logger(), "%s %s", role.c_str(), debug.c_str());
  while (rclcpp::ok()) {
    executor.spin_some();
    if (app) {
      app->processEvents();
      if (!preview->isVisible()) break;
    }
    scheduler::Frame frame;
    if ((!camera->streaming() && !camera->reconnect()) || !camera->read(frame)) {
      if (!camera->streaming()) {
        tracker.reset();
        if (preview) preview->set_image(nullptr);
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(camera->streaming() ? 1 : 30));
      continue;
    }
    std::vector<scheduler::Box> boxes;
    std::vector<int> track_ids;
    if (model != "off" && !failed) {
      try {
        if (!detector) {
          detector = std::make_unique<scheduler::Detector>(model, role == "main" ? 1280 : 640);
          RCLCPP_INFO(camera->get_logger(), "Loaded %s", model.c_str());
        }
        if (role == "main") {
          boxes = detector->detect(*frame.image, tracking::BotSort::low_score);
          track_ids = tracker.update(boxes);
        } else {
          boxes = detector->detect(*frame.image);
        }
      } catch (const std::exception& error) {
        RCLCPP_ERROR(camera->get_logger(), "%s: %s, capture only until restart",
                     model.c_str(), error.what());
        failed = true;
        detector.reset();
        if (preview) preview->setWindowTitle(QString::fromStdString(role + " - inference failed"));
      }
    }
    std::vector<std::optional<radar::Armor>> identities(boxes.size());
    if (detector && armor_enabled && !boxes.empty()) {
      try {
        if (!armor) armor = std::make_unique<radar::ArmorDetector>(args[4], args[5]);
        for (size_t i = 0; i < boxes.size(); ++i) {
          if (!track_ids.empty() && track_ids[i] < 0) continue;
          identities[i] = armor->detect(*frame.image, boxes[i]);
        }
      } catch (const std::exception& error) {
        RCLCPP_ERROR(camera->get_logger(), "Armor disabled until restart: %s", error.what());
        armor_enabled = false;
        armor.reset();
      }
    }
    int count = detector ? static_cast<int>(boxes.size()) : -1;
    if (!track_ids.empty())
      count = std::count_if(track_ids.begin(), track_ids.end(), [](int id) { return id >= 0; });
    std::vector<std::optional<cv::Point3d>> positions;
    std::vector<lidar_fusion::Observation> observations;
    if (projector) {
      positions.resize(boxes.size());
      for (size_t i=0; i<boxes.size(); ++i) {
        if (role=="main" && (!identities[i] || i>=track_ids.size() || track_ids[i]<0)) continue;
        const auto& box = boxes[i];
        auto ray = projector->vehicle_position(
            {box.x1, box.y1, box.x2-box.x1, box.y2-box.y1});
        if (!ray) continue;
        if (role=="main") {
          observations.push_back({i,track_ids[i],identities[i]->class_id,identities[i]->score,*ray});
        } else {
          positions[i] = blue ? cv::Point3d(28-ray->x,15-ray->y,ray->z) : *ray;
        }
      }
    }
    if (publisher && role=="main") {
      publisher->publish(fusion.match(observations,frame.stamp,positions,blue));
    } else if (publisher) {
      auto msg = positions::make_frame(frame.stamp,blue);
      for (size_t i=0; i<positions.size(); ++i) {
        if (!positions[i]) continue;
        const auto& p = *positions[i];
        const auto& id = identities[i];
        positions::add_projection(msg,p.x,p.y,p.z,id ? id->label() : "unknown",
                                  id ? id->score : 0.0);
      }
      publisher->publish(msg);
    }
    const auto now = Clock::now();
    if (now >= next_log) {
      if (project) {
        std::error_code ec;
        const auto stamp = std::filesystem::last_write_time(yaml,ec);
        if (!ec && stamp != modified) reload_projection();
      }
      RCLCPP_INFO(camera->get_logger(), "%s seq=%lu RGB %dx%d stamp=%.6f vehicles=%d",
                  role.c_str(), static_cast<unsigned long>(frame.seq),
                  frame.image->cols, frame.image->rows, frame.stamp, count);
      for (size_t i = 0; i < positions.size(); ++i) {
        if (!positions[i]) continue;
        const auto& point = *positions[i];
        const auto label = identities[i] ? identities[i]->label() : "unknown";
        RCLCPP_INFO(camera->get_logger(), "%s box=%zu %s field_m=(%.3f, %.3f, %.3f)",
                    role.c_str(), i, label.c_str(), point.x, point.y, point.z);
      }
      next_log = now + std::chrono::seconds(1);
    }
    if (preview) preview->set_image(frame.image, std::move(boxes), std::move(track_ids),
                                    std::move(identities), std::move(positions));
  }
  camera->close();
  rclcpp::shutdown();
  return 0;
}
