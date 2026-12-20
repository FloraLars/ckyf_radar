#include "lidar_fusion/fusion.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>

namespace lidar_fusion {
namespace {
constexpr double age = 0.20, gate = 1.5;
bool valid(cv::Point3d p) {
  return p.x >= 0 && p.x <= 28 && p.y >= 0 && p.y <= 15 && std::isfinite(p.z);
}
struct Choice {
  double cost = std::numeric_limits<double>::infinity();
  std::array<int,10> cars{}, points{};
};
}

bool Fusion::update(const Cloud& c, double received) {
  points_.clear();
  received_ = received;
  stamp_ = c.header.stamp.sec + c.header.stamp.nanosec * 1e-9;
  if (c.header.frame_id != "rm_frame" || c.is_bigendian ||
      c.point_step < 12 || size_t(c.width)*c.point_step > c.row_step ||
      size_t(c.height)*c.row_step > c.data.size()) return false;
  if (!c.width || !c.height) return true;
  unsigned offsets[3];
  for (int i=0; i<3; ++i) {
    auto f = std::find_if(c.fields.begin(),c.fields.end(),[i](const auto& field) {
      return field.name == std::string(1,"xyz"[i]);
    });
    if (f == c.fields.end() || f->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
        f->count != 1 || f->offset > c.point_step-4) return false;
    offsets[i] = f->offset;
  }
  for (size_t y=0; y<c.height; ++y) {
    for (size_t x=0; x<c.width; ++x) {
      const auto* data = c.data.data()+y*c.row_step+x*c.point_step;
      float xyz[3];
      for (int i=0; i<3; ++i) std::memcpy(xyz+i,data+offsets[i],4);
      cv::Point3d p(xyz[0],xyz[1],xyz[2]);
      if (valid(p)) points_.push_back(p);
    }
  }
  return true;
}

Output Fusion::match(const std::vector<Observation>& cars, double stamp,
                     Positions& positions, bool blue) const {
  Output out;
  std::fill(positions.begin(),positions.end(),std::nullopt);
  out.header.frame_id = blue ? "uwb_blue" : "rm_frame";
  if (!(stamp >= 0 && stamp < 2147483648.0)) return out;
  const auto ns = std::llround(stamp*1e9);
  out.header.stamp.sec = ns/1000000000;
  out.header.stamp.nanosec = ns%1000000000;
  if (points_.empty() || cars.empty() || stamp < received_ || stamp-received_ > age ||
      (stamp_ != 0 && std::abs(stamp-stamp_) > age)) return out;

  std::vector<bool> used(points_.size());
  // Each box has exactly one identity. Iterate clusters once in each pass.
  // A descending identity mask prevents assigning the same cluster twice.
  for (bool gray : {false,true}) {
    const int states = gray ? 32 : 1024;
    std::vector<Choice> dp(states);
    dp[0].cost = 0;
    int best = 0;
    for (size_t j=0; j<points_.size(); ++j) {
      if (used[j]) continue;
      for (int mask=states-1; mask>=0; --mask) {
        if (!std::isfinite(dp[mask].cost)) continue;
        for (size_t i=0; i<cars.size(); ++i) {
          const auto& c = cars[i];
          int id = c.identity - (gray ? 10 : 0);
          if (id<0 || id>=(gray?5:10) || (mask & (1<<id)) ||
              c.track<0 || c.box>=positions.size() || !valid(c.ray) ||
              !(c.score >= (gray?0.40:0.30) && c.score<=1)) continue;
          double d = std::hypot(c.ray.x-points_[j].x,c.ray.y-points_[j].y);
          if (d>gate) continue;
          double cost = dp[mask].cost + (gray?1.5:2)*(1-c.score) + (gray?3:6)*d/gate;
          int next = mask | (1<<id);
          if (cost>=dp[next].cost) continue;
          dp[next] = dp[mask];
          dp[next].cost = cost;
          dp[next].cars[id] = i;
          dp[next].points[id] = j;
          int more = __builtin_popcount(next)-__builtin_popcount(best);
          if (more>0 || (more==0 && cost<dp[best].cost)) best = next;
        }
      }
    }
    for (int id=0; id<10; ++id) {
      if (!(best & (1<<id))) continue;
      const auto& c = cars[dp[best].cars[id]];
      int j = dp[best].points[id];
      used[j] = true;
      auto p = points_[j];
      if (blue) p = {28-p.x,15-p.y,p.z};
      positions[c.box] = p;
      auto& det = out.detections.emplace_back();
      det.header = out.header;
      det.id = std::to_string(c.track);
      auto& result = det.results.emplace_back();
      result.hypothesis.class_id = std::string(1,"BRG"[c.identity/5])+"12347"[id%5];
      result.hypothesis.score = c.score;
      auto& pose = result.pose.pose;
      pose.position.x = p.x;
      pose.position.y = p.y;
      pose.position.z = p.z;
      pose.orientation.w = 1;
      det.bbox.center = pose;
    }
  }
  return out;
}
}
