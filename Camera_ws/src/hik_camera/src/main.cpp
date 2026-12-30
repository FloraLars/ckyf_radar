#include "hik_camera/aux_camera.hpp"
#include "hik_camera/main_camera.hpp"
#include "preview.hpp"
#include <QLabel>
#include <QScreen>
#include "timing.hpp"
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
  const auto yaml = share + "/config/" + role + ".yaml";
  const auto config = hik_camera::PackageConfig::load(yaml);
  std::shared_ptr<hik_camera::HikCamera> camera;
  if (role == "main") {
    camera = std::make_shared<hik_camera::MainCamera>(config.camera);
  } else {
    const size_t index = role == "aux0" ? 0 : 1;
    if (config.camera.serial.empty()) {
      std::cerr << role << " disabled or missing serial\n";
      rclcpp::shutdown();
      return 0;
    }
    camera = std::make_shared<hik_camera::AuxCamera>(index, config.camera);
  }

  const std::string model = args.size() > 3 ? args[3] : "off";
  std::unique_ptr<projection::Projector> projector;
  const bool close_range = role=="main" && camera->declare_parameter<bool>("close_range",false);
  const bool project = model != "off";
  const bool blue = camera->declare_parameter<bool>("blue",false);
  lidar_fusion::Fusion fusion(config.buffer_size, config.max_time_diff_ms/1000.,
                              config.max_buffer_age_ms/1000.);
  rclcpp::Subscription<lidar_fusion::Cloud>::SharedPtr clusters;
  rclcpp::Publisher<positions::Frame>::SharedPtr publisher;
  if (project)
    publisher = camera->create_publisher<positions::Frame>(positions::topic(role),1);
  if (role == "main" && project) {
    clusters = camera->create_subscription<lidar_fusion::Cloud>(
        "/livox/lidar_cluster",rclcpp::SensorDataQoS().keep_last(config.buffer_size),
        [&](lidar_fusion::Cloud::ConstSharedPtr cloud) {
          if (!fusion.update(std::move(cloud),camera->now().seconds()))
            RCLCPP_WARN_THROTTLE(camera->get_logger(),*camera->get_clock(),5000,
                                 "Rejected clusters: check rm_frame and ROS timestamps");
        });
  }
  std::filesystem::file_time_type modified{};
  auto reload_projection = [&] {
    if (!project) return;
    std::error_code ec;
    modified = std::filesystem::last_write_time(yaml,ec);
    if (ec) return;
    const auto fresh = hik_camera::PackageConfig::load(yaml);
    const auto& params = fresh.camera;
    if (params.serial != camera->params().serial || params.K.size()!=9 ||
        params.R.size()!=9 || params.t.size()!=3) {
      RCLCPP_WARN(camera->get_logger(), "Check serial and calibration before projection");
      return;
    }
    const auto mesh = ament_index_cpp::get_package_share_directory("projection")
                      + "/field/RMUC2026.ply";
    auto candidate = std::make_unique<projection::Projector>(
        mesh, params.K, params.dist_coeffs, params.R, params.t);
    if (!candidate->ready()) {
      RCLCPP_WARN(camera->get_logger(), "Projection unavailable, check camera calibration");
      return;
    }
    fusion.reset();
    projector = std::move(candidate);
  };
  reload_projection();
  std::unique_ptr<radar::Detector> detector;
  std::unique_ptr<radar::ArmorDetector> armor;
  const bool armor_enabled = args.size() == 6;
  tracking::BotSort tracker;
  bool inspect_next = false;
  std::unique_ptr<QApplication> app;
  std::unique_ptr<Preview> preview;
  std::unique_ptr<QLabel> comparison_view;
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
      const auto params = hik_camera::PackageConfig::load(yaml).camera;
      auto points = ament_index_cpp::get_package_share_directory("camera_calibration")
                    + "/config/keypoints.txt";
      if (calibration::open_dialog(preview.get(),*image,role,params.K,params.dist_coeffs,
                                   points,yaml)) {
        RCLCPP_INFO(camera->get_logger(), "Saved %s extrinsics to %s",role.c_str(),yaml.c_str());
        reload_projection();
      }
      tracker.reset();
      fusion.reset();
      preview->set_fusion({});
    });
    if (project) {
      preview->setWindowTitle(preview->windowTitle() + " | B: 推理对照");
      auto* inspect = new QShortcut(QKeySequence(Qt::Key_B),preview.get());
      inspect->setAutoRepeat(false);
      QObject::connect(inspect,&QShortcut::activated,preview.get(),[&]{ inspect_next=true; });
    }
    preview->show();
  }

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(camera);
  using Clock = std::chrono::steady_clock;
  Timing timing;
  const bool metrics = camera->declare_parameter<bool>("timing",true);
  Clock::time_point next_log{};
  RCLCPP_INFO(camera->get_logger(), "%s %s", role.c_str(), debug.c_str());
  unsigned processed=0, synced=0, matched=0;
  auto publish_ready = [&] {
    const double now = camera->now().seconds();
    while (auto frame = fusion.takeReady(now,config.camera_wait_ms/1000.)) {
      // The downstream receiver discards frames older than 300 ms after a stall.
      if (now-frame->stamp > 0.300) continue;
      const auto& observations = frame->observations;
      lidar_fusion::Positions positions(frame->boxes);
      lidar_fusion::Diagnostics diag;
      auto mode = armor_enabled ? lidar_fusion::Mode::Armor : lidar_fusion::Mode::Track;
      auto output = fusion.match(observations,frame->stamp,positions,blue,now,
                                 mode,frame->report ? &diag : nullptr);
      publisher->publish(output);
      ++processed;
      if (fusion.offset_ms()) ++synced;
      if (!output.detections.empty()) ++matched;
      if (preview) {
        QString text = QString("Fusion #%1").arg(frame->seq);
        for (const auto& car : observations) {
          const auto& p = positions[car.box];
          if (p) text += QString("  T%1 (%2, %3) m").arg(car.track).arg(p->x,0,'f',2).arg(p->y,0,'f',2);
        }
        preview->set_fusion(text);
      }
      if (frame->report) {
        const auto dt = diag.nearest_ms ? cv::format("%.2f",*diag.nearest_ms) : "NA";
        const char* vision = !frame->calibrated ? "no_calibration" : !frame->boxes ? "no_vehicle" :
                             !frame->tracked ? "no_track" : observations.empty() ? "no_projection" : "ready";
        RCLCPP_INFO(camera->get_logger(),
            "fusion seq=%lu mode=%s vision=%s boxes=%zu tracked=%d rays=%zu lidar=%s points=%zu "
            "lidar-image_ms=%s limit_ms=%.1f matched=%zu age_ms=%.1f "
            "interval_frames=%u synced_frames=%u matched_frames=%u",
            static_cast<unsigned long>(frame->seq),armor_enabled ? "armor" : "track",vision,
            frame->boxes,frame->tracked,observations.size(),diag.status,diag.points,dt.c_str(),
            config.max_time_diff_ms,output.detections.size(),(now-frame->stamp)*1000,
            processed,synced,matched);
        processed=synced=matched=0;
        for (size_t i=0; i<observations.size(); ++i) {
          const auto& car = observations[i];
          const auto& row = diag.comparisons[i];
          auto point = row.point ? cv::format("(%.3f,%.3f) distance_m=%.3f",
                                               row.point->x,row.point->y,row.distance) : "NA distance_m=NA";
          RCLCPP_INFO(camera->get_logger(),
              "track=%d rm_frame camera=(%.3f,%.3f) lidar=%s reason=%s",
              car.track,car.ray.x,car.ray.y,point.c_str(),row.reason);
        }
      }
    }
  };
  while (rclcpp::ok()) {
    executor.spin_some();
    if (clusters) publish_ready();
    if (app) {
      app->processEvents();
      if (!preview->isVisible()) break;
    }
    if (metrics) {
      auto report = timing.report(Clock::now());
      if (!report.empty()) RCLCPP_INFO(camera->get_logger(),"%s %s",role.c_str(),report.c_str());
    }
    radar::Frame frame;
    const auto begin = Clock::now();
    if ((!camera->streaming() && !camera->reconnect()) || !camera->read(frame)) {
      if (!camera->streaming()) {
        tracker.reset();
        fusion.reset();
        if (preview) {
          preview->set_fusion({});
          preview->set_image(nullptr);
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(camera->streaming() ? 1 : 30));
      continue;
    }
    if (metrics) timing.record(Timing::Read,begin);
    std::vector<radar::Box> boxes;
    std::vector<int> track_ids;
    cv::Mat comparison;
    if (project) {
      if (!detector) {
        detector = std::make_unique<radar::Detector>(model, role == "main" ? 1280 : 640);
        RCLCPP_INFO(camera->get_logger(), "Loaded %s", model.c_str());
      }
      auto start=Clock::now();
      boxes = detector->detect(*frame.image, role=="main" ? tracking::BotSort::low_score : 0.3f,
                               close_range, inspect_next ? &comparison : nullptr);
      if (metrics) timing.record(Timing::Car,start);
      if (role=="main") {
        start=Clock::now();
        track_ids = tracker.update(boxes);
        if (metrics) timing.record(Timing::Track,start);
      }
    }
    std::vector<std::optional<radar::Armor>> identities(boxes.size());
    if (detector && armor_enabled && !boxes.empty()) {
      if (!armor) armor = std::make_unique<radar::ArmorDetector>(args[4], args[5]);
      const auto start=Clock::now();
      double digit_ms=0;
      for (size_t i = 0; i < boxes.size(); ++i) {
        if (!track_ids.empty() && track_ids[i] < 0) continue;
        identities[i] = armor->detect(*frame.image, boxes[i]);
        digit_ms+=armor->last_digit_ms();
      }
      if (metrics) {
        timing.samples[Timing::Armor].push_back(Timing::ms(start)-digit_ms);
        if (digit_ms>0) timing.samples[Timing::Digit].push_back(digit_ms);
      }
    }
    int count = detector ? static_cast<int>(boxes.size()) : -1;
    if (!track_ids.empty())
      count = std::count_if(track_ids.begin(), track_ids.end(), [](int id) { return id >= 0; });
    std::vector<std::optional<cv::Point3d>> positions;
    std::vector<lidar_fusion::Observation> observations;
    const bool report = clusters && Clock::now() >= next_log;
    if (projector) {
      auto start=Clock::now();
      if (!clusters) positions.resize(boxes.size());
      for (size_t i=0; i<boxes.size(); ++i) {
        if (role=="main" && (i>=track_ids.size() || track_ids[i]<0)) continue;
        if (role=="main" && armor_enabled && !identities[i]) {
          if (report) RCLCPP_INFO(camera->get_logger(),"track=%d reason=no_armor",track_ids[i]);
          continue;
        }
        const auto& box = boxes[i];
        auto ray = projector->vehicle_position(
            {box.x1, box.y1, box.x2-box.x1, box.y2-box.y1});
        if (!ray) {
          if (report) RCLCPP_INFO(camera->get_logger(),"track=%d reason=projection_miss",track_ids[i]);
          continue;
        }
        if (role=="main") {
          observations.push_back({i,track_ids[i],armor_enabled ? identities[i]->class_id : -1,
                                  armor_enabled ? identities[i]->score : box.score,*ray});
        } else {
          positions[i] = blue ? cv::Point3d(28-ray->x,15-ray->y,ray->z) : *ray;
        }
      }
      if (metrics) timing.record(Timing::Projection,start);
    }
    if (publisher && role=="main") {
      auto start=Clock::now();
      executor.spin_some();  // Include clusters received during inference.
      fusion.enqueue({frame.stamp,frame.seq,boxes.size(),count,bool(projector),report,
                      std::move(observations)});
      publish_ready();
      if (metrics) timing.record(Timing::Fusion,start);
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
    if (metrics) timing.record(Timing::Total,begin);
    const auto now = Clock::now();
    if (clusters ? report : now >= next_log) {
      if (project) {
        std::error_code ec;
        const auto stamp = std::filesystem::last_write_time(yaml,ec);
        if (!ec && stamp != modified) reload_projection();
      }
      RCLCPP_INFO(camera->get_logger(), "%s seq=%lu RGB %dx%d stamp=%.6f vehicles=%d",
                  role.c_str(), static_cast<unsigned long>(frame.seq),
                  frame.image->cols, frame.image->rows, frame.stamp, count);
      if (role=="main" && preview && !boxes.empty()) {
        const auto& b=boxes.front();
        RCLCPP_INFO(camera->get_logger(),"raw=%zu top=%.3f box=(%.0f,%.0f,%.0f,%.0f) close_range=%d",
                    boxes.size(),b.score,b.x1,b.y1,b.x2,b.y2,close_range);
      }
      for (size_t i = 0; i < positions.size(); ++i) {
        if (!positions[i]) continue;
        const auto& point = *positions[i];
        const auto label = identities[i] ? identities[i]->label() :
                           role=="main" ? "track_"+std::to_string(track_ids[i]) : "unknown";
        RCLCPP_INFO(camera->get_logger(), "%s box=%zu %s field_m=(%.3f, %.3f, %.3f)",
                    role.c_str(), i, label.c_str(), point.x, point.y, point.z);
      }
      next_log = now + std::chrono::seconds(1);
    }
    if (!comparison.empty()) {
      inspect_next = false;
      if (!comparison_view) comparison_view = std::make_unique<QLabel>();
      comparison_view->setWindowTitle(QString::fromStdString(role + " frame " + std::to_string(frame.seq)));
      QImage image(comparison.data,comparison.cols,comparison.rows,comparison.step,QImage::Format_RGB888);
      auto bounds = QApplication::primaryScreen()->availableGeometry().size()*0.9;
      comparison_view->setPixmap(QPixmap::fromImage(image).scaled(
          bounds.boundedTo(image.size()),Qt::KeepAspectRatio,Qt::SmoothTransformation));
      comparison_view->adjustSize();
      comparison_view->show();
      comparison_view->raise();
    }
    if (preview) preview->set_image(frame.image, std::move(boxes), std::move(track_ids),
                                    std::move(identities), std::move(positions));
  }
  camera->close();
  rclcpp::shutdown();
  return 0;
}
