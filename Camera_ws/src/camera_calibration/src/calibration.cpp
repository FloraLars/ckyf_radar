#include "camera_calibration/calibration.hpp"
#include <opencv2/calib3d.hpp>
#include <yaml-cpp/yaml.h>
#include <QFileInfo>
#include <QDir>
#include <memory>
#include <QLockFile>
#include <QSaveFile>
#include <QDateTime>
#include <QUuid>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <optional>

namespace calibration {
Result solve(const std::vector<cv::Point3d>& world, const std::vector<cv::Point2d>& pixels,
             const std::vector<double>& K, const std::vector<double>& distortion) {
  auto failure = [](const char* reason) {
    Result result{};
    result.error = reason;
    return result;
  };
  if (world.size()<4 || pixels.size()!=world.size())
    return failure("至少需要四组对应点");
  if (K.size()!=9 || !(K[0]>0 && K[4]>0) || !cv::checkRange(cv::Mat(K)))
    return failure("相机内参无效");
  for (size_t i=0; i<world.size(); ++i)
    for (size_t j=0; j<i; ++j)
      if (cv::norm(world[i]-world[j])<1e-8 || cv::norm(pixels[i]-pixels[j])<1)
        return failure("存在重复关键点");
  cv::Matx33d camera(K.data());
  cv::Vec3d r,t;
  // Iterative DLT needs six non-planar points. Seed shorter sets with SQPnP.
  bool seed = world.size()<6;
  if (seed && !cv::solvePnP(world,pixels,camera,distortion,r,t,false,cv::SOLVEPNP_SQPNP))
    return failure("初始位姿求解失败");
  if (!cv::solvePnP(world,pixels,camera,distortion,r,t,seed,cv::SOLVEPNP_ITERATIVE))
    return failure("PnP 求解失败");
  Result out{};
  cv::Rodrigues(r,out.pose.R);
  out.pose.t = t;
  cv::projectPoints(world,r,t,camera,distortion,out.projected);
  for (size_t i=0; i<world.size(); ++i) {
    const double error = cv::norm(out.projected[i]-pixels[i]);
    const auto& p = world[i];
    if (!std::isfinite(error) || !((out.pose.R*cv::Vec3d(p.x,p.y,p.z)+t)[2]>0))
      return failure("存在相机背后的点或无效解，请检查点序");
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
std::optional<Pose> read_pose(const YAML::Node& node) {
  if (!node || !node["R"].IsSequence() || !node["t"].IsSequence()) return std::nullopt;
  Pose p;
  for (int i=0; i<3; ++i) {
    for (int j=0; j<3; ++j) p.R(i,j) = node["R"][i][j].as<double>(NAN);
    p.t[i] = node["t"][i][0].as<double>(NAN);
  }
  if (!cv::checkRange(cv::Mat(p.t)) || !cv::checkRange(cv::Mat(p.R)) ||
      std::abs(cv::determinant(p.R)-1)>1e-3 ||
      cv::norm(p.R.t()*p.R-cv::Matx33d::eye())>1e-3)
    return std::nullopt;
  return p;
}
}  // namespace

namespace {
struct Update {
  QString file;
  std::string text;
  std::unique_ptr<QSaveFile> output;
};

Update prepare(const QString& file, const Pose& main, bool compose_aux, bool relative_aux) {
  QFile input(file);
  if (!input.open(QIODevice::ReadOnly)) return {};
  const auto original = input.readAll();
  input.close();
  auto root = YAML::Load(original.toStdString());
  // Patch numeric scalars in reverse order to preserve comments and YAML layout.
  std::vector<std::pair<int,double>> edits;
  auto write_pose = [&](const YAML::Node& node,const Pose& p) {
    for (int i=0; i<3; ++i) {
      for (int j=0; j<3; ++j) edits.emplace_back(node["R"][i][j].Mark().pos,p.R(i,j));
      edits.emplace_back(node["t"][i][0].Mark().pos,p.t[i]);
    }
  };
  const auto cal = root["calibration"];
  if (compose_aux) {
    auto rel = read_pose(root["relative_to_main"]);
    if (!rel) return {};
    write_pose(cal,compose(main,*rel));
  } else {
    write_pose(cal,main);
  }
  if (relative_aux) {
    const auto path = QFileInfo(file).dir().filePath("main.yaml").toStdString();
    QFile reference(QString::fromStdString(path));
    if (!reference.open(QIODevice::ReadOnly)) return {};
    auto pose = read_pose(YAML::Load(reference.readAll().toStdString())["calibration"]);
    if (!pose) return {};
    write_pose(root["relative_to_main"],relative(*pose,main));
  }
  std::string text = original.toStdString();
  std::sort(edits.rbegin(),edits.rend());
  for (auto [at,value] : edits) {
    if (at<0 || size_t(at)>=text.size() || !std::isfinite(value))
      return {};
    auto end = text.find_first_not_of("0123456789+-.eE",at);
    if (end==size_t(at)) return {};
    std::ostringstream number;
    number << std::setprecision(15) << value;
    text.replace(at,end-at,number.str());
  }
  YAML::Load(text);
  return {file,std::move(text),std::make_unique<QSaveFile>(file)};
}
}

std::string save(const std::string& path, const std::string& role, const Pose& pose, bool sync_aux) {
  const auto file = QFileInfo(QString::fromStdString(path)).canonicalFilePath();
  if (file.isEmpty() || QFileInfo(file).baseName().toStdString()!=role)
    return "标定文件与相机不匹配";
  const auto dir = QFileInfo(file).dir();
  QLockFile lock(dir.filePath(".calibration.lock"));
  if (!lock.tryLock()) return "其他相机正在保存，请重试";
  std::vector<Update> changes;
  changes.push_back(prepare(file,pose,false,role!="main"));
  if (role=="main" && sync_aux) {
    for (auto name : {"aux0.yaml","aux1.yaml"})
      changes.push_back(prepare(dir.filePath(name),pose,true,false));
  }
  for (const auto& u : changes)
    if (!u.output) return "请检查标定文件、主相机外参和相对位姿";
  const auto suffix = "."+QDateTime::currentDateTimeUtc().toString("yyyyMMddHHmmsszzz")+"."+QUuid::createUuid().toString(QUuid::Id128)+".bak";
  for (auto& u : changes) {
    if (!QFile::copy(u.file,u.file+suffix) || !u.output->open(QIODevice::WriteOnly) ||
        u.output->write(u.text.data(),u.text.size())!=qint64(u.text.size()))
      return "无法备份或写入，原文件已保留";
  }
  for (auto& u : changes) {
    if (!u.output->commit())
      return "保存失败，请检查已写入的文件及备份 " + suffix.toStdString();
  }
  return {};
}
}  // namespace calibration
