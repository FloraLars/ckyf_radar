#include "projection/projector.hpp"

#include <opencv2/calib3d.hpp>
#include <vtkGenericCell.h>
#include <vtkNew.h>
#include <vtkPLYReader.h>
#include <vtkPolyData.h>
#include <vtkStaticCellLocator.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace projection {
struct Projector::Impl {
  cv::Matx33d K, camera_to_field;
  std::vector<double> distortion;
  cv::Vec3d origin;
  double length;
  vtkNew<vtkStaticCellLocator> locator;
};

Projector::Projector(const std::string& mesh, const std::vector<double>& K,
                     const std::vector<double>& distortion, const std::vector<double>& R,
                     const std::vector<double>& t) : impl_(std::make_unique<Impl>()) {
  const auto n = distortion.size();
  if (K.size()!=9 || R.size()!=9 || t.size()!=3 ||
      !(n==0 || n==4 || n==5 || n==8 || n==12 || n==14))
    throw std::invalid_argument("Invalid camera calibration dimensions");
  for (const auto* v : {&K, &distortion, &R, &t})
    for (double x : *v)
      if (!std::isfinite(x)) throw std::invalid_argument("Non-finite calibration");

  auto& p = *impl_;
  p.K = cv::Matx33d(K.data());
  p.distortion = distortion;
  const cv::Matx33d rotation(R.data());
  if (K[0]<=0 || K[4]<=0 || std::abs(K[8]-1)>1e-6 ||
      std::abs(cv::determinant(rotation)-1)>1e-3 ||
      cv::norm(rotation.t()*rotation-cv::Matx33d::eye())>1e-3)
    throw std::invalid_argument("Invalid camera intrinsics or rotation");
  p.camera_to_field = rotation.t();
  p.origin = -(p.camera_to_field * cv::Vec3d(t.data()));

  vtkNew<vtkPLYReader> reader;
  reader->SetFileName(mesh.c_str());
  reader->Update();
  auto* field = reader->GetOutput();
  if (!field || !field->GetNumberOfPolys())
    throw std::runtime_error("Cannot read field mesh: " + mesh);

  // A ray need only reach the farthest corner of the mesh bounds.
  const auto* bounds = field->GetBounds();
  double max_depth = -INFINITY;
  p.length = 0;
  for (int i=0; i<8; ++i) {
    cv::Vec3d corner(bounds[i&1], bounds[2+((i>>1)&1)], bounds[4+((i>>2)&1)]);
    p.length = std::max(p.length, cv::norm(corner-p.origin));
    max_depth = std::max(max_depth, (rotation*(corner-p.origin))[2]);
  }
  if (max_depth <= 0)
    throw std::invalid_argument("Entire field behind camera. Check world-to-camera R and t");
  p.locator->SetDataSet(field);
  p.locator->BuildLocator();
}

Projector::~Projector() = default;

std::optional<cv::Point3d> Projector::pixel_to_world(cv::Point2d pixel) const {
  if (!std::isfinite(pixel.x) || !std::isfinite(pixel.y)) return {};
  const auto& p = *impl_;
  std::vector<cv::Point2d> normalized;
  cv::undistortPoints(std::vector<cv::Point2d>{pixel}, normalized, p.K, p.distortion);
  const auto d = p.camera_to_field * cv::Vec3d(normalized[0].x,normalized[0].y,1);
  if (!std::isfinite(cv::norm(d))) return {};
  const auto end = p.origin + cv::normalize(d)*(p.length+1);
  double fraction, hit[3], local[3];
  int sub_id;
  vtkIdType cell_id;
  vtkNew<vtkGenericCell> cell;
  if (!p.locator->IntersectWithLine(p.origin.val,end.val,1e-8,fraction,hit,
                                    local,sub_id,cell_id,cell) || !(fraction>0))
    return {};
  return cv::Point3d(hit[0],hit[1],hit[2]);
}

std::optional<cv::Point3d> Projector::vehicle_position(const cv::Rect2d& box) const {
  if (box.empty()) return {};
  return pixel_to_world({box.x + box.width/2, box.y + box.height});
}
}  // namespace projection
