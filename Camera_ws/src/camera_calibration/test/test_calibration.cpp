#include <cassert>
#include "camera_calibration/calibration.hpp"
#include <opencv2/calib3d.hpp>
#include <QApplication>
#include <QTemporaryDir>
#include <QFile>
#include <QTimer>
#include <QDialog>
#include <yaml-cpp/yaml.h>
#include <iostream>
int main(int argc, char** argv) {
  QApplication app(argc,argv);
  std::vector<double> K{950,0,640,0,910,360,0,0,1}, D{-0.1,0.02,0.001,0.002,0};
  std::vector<cv::Point3d> world{{0,0,0},{1,0,0},{0,1,0},{1,1,1},{0,2,1},{2,1,0}};
  cv::Vec3d r{0.1,0.2,0.05}, t{0.5,0.2,10};
  cv::Matx33d R;
  cv::Rodrigues(r,R);
  for (int n : {6,5,4}) {
    world.resize(n);
    std::vector<cv::Point2d> uv;
    cv::projectPoints(world,r,t,cv::Matx33d(K.data()),D,uv);
    auto result = calibration::solve(world,uv,K,D);
    std::cout << n << " pts: " << result.mean_error << " px\n";
    assert(result.error.empty() && result.max_error<1e-4 && cv::norm(result.pose.t-t)<1e-5);
  }
  calibration::Pose main{R,t}, aux{cv::Matx33d::eye(),{2,3,4}};
  auto restored = calibration::compose(main,calibration::relative(main,aux));
  assert(cv::norm(restored.R-aux.R)<1e-9 && cv::norm(restored.t-aux.t)<1e-9);
  QTemporaryDir dir;
  for (auto name : {"main.yaml","aux0.yaml","aux1.yaml"})
    assert(QFile::copy(QString(argv[1])+"/"+name,dir.filePath(name)));
  auto file = dir.filePath("main.yaml");
  auto link = dir.filePath("link.yaml");
  assert(QFile::link(file,link));
  auto contents = [&](QString name) {
    QFile input(dir.filePath(name));
    assert(input.open(QIODevice::ReadOnly));
    return input.readAll();
  };
  auto before = contents("aux0.yaml");
  assert(calibration::save(link.toStdString(),"main",main,false).empty());
  assert(before == contents("aux0.yaml") && contents("main.yaml").startsWith("#"));
  assert(calibration::save(dir.filePath("aux0.yaml").toStdString(),"aux0",aux,false).empty());
  assert(calibration::save(dir.filePath("aux1.yaml").toStdString(),"aux1",aux,false).empty());
  main.t[0]+=1;
  assert(calibration::save(link.toStdString(),"main",main,true).empty());
  assert(QFileInfo(link).isSymLink());
  for (auto name : {"aux0.yaml","aux1.yaml"}) {
    auto entry=YAML::Load(contents(name).toStdString())["calibration"];
    assert(std::abs(entry["t"][0][0].as<double>()-2-R(0,0))<1e-8);
  }
  QTimer::singleShot(100,[] { if(auto* w=QApplication::activeModalWidget()) w->close(); });
  assert(!calibration::open_dialog(nullptr,cv::Mat::zeros(720,1280,CV_8UC3),
                                   "main",K,D,argv[2],file.toStdString()));
}
