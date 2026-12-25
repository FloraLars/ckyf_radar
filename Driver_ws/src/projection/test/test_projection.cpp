#include <cassert>
#include "projection/projector.hpp"
#include <opencv2/calib3d.hpp>
#include <iostream>

int main(int argc, char** argv) {
  assert(argc == 3);
  std::vector<double> K{500,0,320,0,500,240,0,0,1}, D{0.08,-0.01,0.001,0.002,0};
  std::vector<double> R{1,0,0,0,-1,0,0,0,-1}, t{-2,2,5};
  projection::Projector p(argv[1],K,D,R,t);
  std::vector<cv::Point2d> uv;
  cv::Point3d point(2.6,1.9,1);
  cv::projectPoints(std::vector<cv::Point3d>{point},cv::Matx33d(R.data()),
                    cv::Vec3d(t.data()),cv::Matx33d(K.data()),D,uv);
  auto hit = p.vehicle_position({uv[0].x-25,uv[0].y-60,50,60});
  assert(hit && cv::norm(*hit-point)<1e-5);
  assert(!p.pixel_to_world({-600,240}) && !p.vehicle_position({}));
  projection::Projector missing(argv[1],K,D,{},{});
  assert(!missing.ready() && !missing.pixel_to_world({320,240}));
  projection::Projector bad(argv[1],K,D,R,{-2,2,-5});
  assert(!bad.ready() && !bad.pixel_to_world({320,240}));
  projection::Projector field(argv[2],K,D,R,{-14,7.5,6});
  auto center = field.pixel_to_world({320,240});
  assert(center && std::abs(center->x-14)<1e-5 && std::abs(center->y-7.5)<1e-5);
  // Independent Open3D reference rays on RMUC2026.ply.
  assert(std::abs(center->z - 0.86235714) < 1e-5);
  for (int sign : {-1,1}) {
    double distance = 6 - 0.29865646;
    cv::Point3d target(14+sign*0.5*distance,7.5+sign*0.3*distance,0.29865646);
    cv::projectPoints(std::vector<cv::Point3d>{target},cv::Matx33d(R.data()),
                      cv::Vec3d(-14,7.5,6),cv::Matx33d(K.data()),D,uv);
    auto actual = field.pixel_to_world(uv[0]);
    assert(actual && cv::norm(*actual-target) < 1e-5);
  }
  std::cout << "field hit " << *center << '\n';
}
