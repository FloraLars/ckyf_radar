#include "camera_calibration/calibration.hpp"
#include <opencv2/calib3d.hpp>
#include <yaml-cpp/yaml.h>
#include <QFileInfo>
#include <QLockFile>
#include <QSaveFile>
#include <QDateTime>
#include <QUuid>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace calibration {
Result solve(const std::vector<cv::Point3d>& world, const std::vector<cv::Point2d>& pixels,
             const std::vector<double>& K, const std::vector<double>& distortion) {
  if (world.size()<4 || pixels.size()!=world.size())
    throw std::invalid_argument("至少需要四组对应点");
  if (K.size()!=9 || !(K[0]>0 && K[4]>0) || !cv::checkRange(cv::Mat(K)))
    throw std::invalid_argument("相机内参无效");
  for (size_t i=0; i<world.size(); ++i)
    for (size_t j=0; j<i; ++j)
      if (cv::norm(world[i]-world[j])<1e-8 || cv::norm(pixels[i]-pixels[j])<1)
        throw std::invalid_argument("存在重复关键点");
  cv::Matx33d camera(K.data());
  cv::Vec3d r,t;
  // Iterative DLT needs six non-planar points. Seed shorter sets with SQPnP.
  bool seed = world.size()<6;
  if (seed && !cv::solvePnP(world,pixels,camera,distortion,r,t,false,cv::SOLVEPNP_SQPNP))
    throw std::runtime_error("初始位姿求解失败");
  if (!cv::solvePnP(world,pixels,camera,distortion,r,t,seed,cv::SOLVEPNP_ITERATIVE))
    throw std::runtime_error("PnP 求解失败");
  Result out{};
  cv::Rodrigues(r,out.pose.R);
  out.pose.t = t;
  cv::projectPoints(world,r,t,camera,distortion,out.projected);
  for (size_t i=0; i<world.size(); ++i) {
    const double error = cv::norm(out.projected[i]-pixels[i]);
    const auto& p = world[i];
    if (!std::isfinite(error) || !((out.pose.R*cv::Vec3d(p.x,p.y,p.z)+t)[2]>0))
      throw std::runtime_error("存在相机背后的点或无效解，请检查点序");
    out.mean_error += error/world.size();
    out.max_error = std::max(out.max_error,error);
  }
  return out;
}

Pose relative(const Pose& main, const Pose& aux) {
  auto R = aux.R * main.R.t();
  return {R,aux.t-R*main.t};
}

Pose compose(const Pose& main, const Pose& rel) {
  return {rel.R*main.R,rel.R*main.t+rel.t};
}

namespace {
Pose read_pose(const YAML::Node& node) {
  Pose p;
  for (int i=0; i<3; ++i) {
    for (int j=0; j<3; ++j) p.R(i,j) = node["R"][i][j].as<double>();
    p.t[i] = node["t"][i][0].as<double>();
  }
  if (!cv::checkRange(cv::Mat(p.t)) || !cv::checkRange(cv::Mat(p.R)) ||
      std::abs(cv::determinant(p.R)-1)>1e-3 ||
      cv::norm(p.R.t()*p.R-cv::Matx33d::eye())>1e-3)
    throw std::runtime_error("参考外参无效，请先标定主相机");
  return p;
}
}  // namespace

void save(const std::string& path, const std::string& role, const Pose& pose, bool sync_aux) {
  const auto file = QFileInfo(QString::fromStdString(path)).canonicalFilePath();
  if (file.isEmpty()) throw std::runtime_error("未找到 cameras.yaml");
  QLockFile lock(file+".lock");
  if (!lock.tryLock()) throw std::runtime_error("其他相机正在保存，请重试");
  QFile input(file);
  if (!input.open(QIODevice::ReadOnly)) throw std::runtime_error("无法读取标定文件");
  const auto original = input.readAll();
  input.close();
  auto root = YAML::Load(original.toStdString());
  auto main = root["transform"];
  auto aux = root["auxiliary_cameras"]["cameras"];
  // Patch numeric scalars in reverse order to preserve comments and YAML layout.
  std::vector<std::pair<int,double>> edits;
  auto write_pose = [&](const YAML::Node& node,const Pose& p) {
    for (int i=0; i<3; ++i) {
      for (int j=0; j<3; ++j) edits.emplace_back(node["R"][i][j].Mark().pos,p.R(i,j));
      edits.emplace_back(node["t"][i][0].Mark().pos,p.t[i]);
    }
  };
  if (role=="main") {
    write_pose(main,pose);
    if (sync_aux) for (const auto& entry : aux) {
      auto rel = entry["relative_to_main"];
      if (rel) write_pose(entry,compose(pose,read_pose(rel)));
    }
  } else if (role=="aux0" || role=="aux1") {
    auto entry = aux[role=="aux0" ? 0 : 1];
    write_pose(entry,pose);
    write_pose(entry["relative_to_main"],relative(read_pose(main),pose));
  } else throw std::invalid_argument("Unknown camera role");

  std::string text = original.toStdString();
  std::sort(edits.rbegin(),edits.rend());
  for (auto [at,value] : edits) {
    if (at<0 || size_t(at)>=text.size() || !std::isfinite(value))
      throw std::runtime_error("外参格式无效");
    auto end = text.find_first_not_of("0123456789+-.eE",at);
    if (end==size_t(at)) throw std::runtime_error("外参必须为数值");
    std::ostringstream number;
    number << std::setprecision(15) << value;
    text.replace(at,end-at,number.str());
  }
  YAML::Load(text);
  const auto backup = file+"."+QDateTime::currentDateTimeUtc().toString("yyyyMMddHHmmsszzz")+"."+QUuid::createUuid().toString(QUuid::Id128)+".bak";
  if (!QFile::copy(file,backup)) throw std::runtime_error("备份失败，未修改文件");
  QSaveFile output(file);
  if (!output.open(QIODevice::WriteOnly) ||
      output.write(text.data(),text.size())!=qint64(text.size()) || !output.commit())
    throw std::runtime_error("保存失败，原文件已保留");
}
}  // namespace calibration
