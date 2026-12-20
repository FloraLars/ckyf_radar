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
    CV_Assert(result.max_error<1e-4 && cv::norm(result.pose.t-t)<1e-5);
  }
  calibration::Pose main{R,t}, aux{cv::Matx33d::eye(),{2,3,4}};
  auto restored = calibration::compose(main,calibration::relative(main,aux));
  CV_Assert(cv::norm(restored.R-aux.R)<1e-9 && cv::norm(restored.t-aux.t)<1e-9);
  QTemporaryDir dir;
  auto file = dir.filePath("test.yaml");
  CV_Assert(QFile::copy(argv[1],file));
  auto link = dir.filePath("link.yaml");
  CV_Assert(QFile::link(file,link));
  auto contents = [&] {
    QFile input(file);
    CV_Assert(input.open(QIODevice::ReadOnly));
    return input.readAll();
  };
  const auto before = contents();
  calibration::save(link.toStdString(),"main",main,false);
  const auto after = contents();
  const auto marker = "auxiliary_cameras:";
  CV_Assert(before.contains(marker) && after.contains(marker));
  CV_Assert(before.mid(before.indexOf(marker)) == after.mid(after.indexOf(marker)));
  CV_Assert(after.startsWith(before.left(before.indexOf("transform:"))));
  calibration::save(link.toStdString(),"aux0",aux,false);
  calibration::save(link.toStdString(),"aux1",aux,false);
  main.t[0]+=1;
  calibration::save(link.toStdString(),"main",main,true);
  auto config=YAML::LoadFile(file.toStdString());
  CV_Assert(QFileInfo(link).isSymLink());
  for (const auto& entry:config["auxiliary_cameras"]["cameras"])
    CV_Assert(std::abs(entry["t"][0][0].as<double>()-2-R(0,0))<1e-8);
  QTimer::singleShot(100,[] { if(auto* w=QApplication::activeModalWidget()) w->close(); });
  CV_Assert(!calibration::open_dialog(nullptr,cv::Mat::zeros(720,1280,CV_8UC3),
                                   "main",K,D,argv[2],file.toStdString()));
}
