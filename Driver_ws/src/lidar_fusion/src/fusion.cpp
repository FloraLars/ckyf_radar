#include <cassert>
#include "lidar_fusion/fusion.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <limits>

namespace lidar_fusion {
namespace {
constexpr double gate = 1.5;
bool valid(cv::Point3d p) {
  return p.x >= 0 && p.x <= 28 && p.y >= 0 && p.y <= 15 && std::isfinite(p.z);
}
struct Choice {
  double cost = std::numeric_limits<double>::infinity();
  std::array<int,10> cars{}, points{};
};
}

Fusion::Fusion(size_t capacity, double tolerance, double lifetime)
    : capacity_(capacity), tolerance_(tolerance), lifetime_(lifetime) {
  assert(capacity>0 && capacity<=1000 && tolerance>0 && lifetime>=tolerance && std::isfinite(lifetime) && "Invalid lidar_sync settings");
}

void Fusion::reset() {
  history_.clear();
  pending_.clear();
  offset_ms_.reset();
  last_time_=0;
}

void Fusion::enqueue(CameraResult frame) {
  if (!pending_.empty() && frame.stamp<pending_.back().stamp) reset();
  if (pending_.size()>=capacity_) pending_.pop_front();
  pending_.push_back(std::move(frame));
}

std::optional<CameraResult> Fusion::takeReady(double now, double max_age) {
  prune(now);
  if (pending_.empty()) return std::nullopt;
  const auto& first = pending_.front();
  // Publish in timestamp order, including empty frames. A timeout never widens the gate.
  if (!first.observations.empty() && now-first.stamp<max_age &&
      !nearest(first.stamp,now)) return std::nullopt;
  auto frame = std::move(pending_.front());
  pending_.pop_front();
  return frame;
}

void Fusion::prune(double now) {
  if (now<last_time_) reset();
  last_time_=now;
  while (!history_.empty() && now-history_.front().stamp>lifetime_) history_.pop_front();
}

bool Fusion::update(Cloud::ConstSharedPtr cloud, double received) {
  prune(received);
  if (!cloud || cloud->header.frame_id!="rm_frame") return false;
  auto& t=cloud->header.stamp;
  double stamp=t.sec+t.nanosec*1e-9;
  if (stamp==0) stamp=received;
  if (received-stamp>lifetime_ || stamp-received>tolerance_) return false;
  auto at=std::lower_bound(history_.begin(),history_.end(),stamp,
      [](const Sample& s,double time){ return s.stamp<time; });
  if (at!=history_.end() && at->stamp==stamp) at->cloud=std::move(cloud);
  else history_.insert(at,Sample{stamp,std::move(cloud)});
  if (history_.size()>capacity_) history_.pop_front();
  return true;
}

const Fusion::Sample* Fusion::closest(double stamp, double now) {
  prune(now);
  offset_ms_.reset();
  const Sample* selected = nullptr;
  for (const auto& s : history_) {
    if (!selected || std::abs(s.stamp-stamp)<=std::abs(selected->stamp-stamp))
      selected = &s;
  }
  if (selected && std::abs(selected->stamp-stamp)<=tolerance_+1e-6)
    offset_ms_ = (selected->stamp-stamp)*1000;
  return selected;
}

Cloud::ConstSharedPtr Fusion::nearest(double stamp, double now) {
  auto sample = closest(stamp,now);
  return offset_ms_ ? sample->cloud : nullptr;
}

static bool decode(const Cloud& c, std::vector<cv::Point3d>& points) {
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
      if (valid(p)) points.push_back(p);
    }
  }
  return true;
}

Output Fusion::match(const std::vector<Observation>& cars, double stamp,
                     Positions& positions, bool blue, double now, Mode mode, Diagnostics* debug) {
  if (debug) *debug = {};
  const bool tracks = mode==Mode::Track;
  Output out;
  std::fill(positions.begin(),positions.end(),std::nullopt);
  out.header.frame_id = blue ? "uwb_blue" : "rm_frame";
  if (!(stamp >= 0 && stamp < 2147483648.0)) return out;
  const auto ns = std::llround(stamp*1e9);
  out.header.stamp.sec = ns/1000000000;
  out.header.stamp.nanosec = ns%1000000000;
  auto sample = closest(stamp,now);
  std::vector<cv::Point3d> points;
  // Out-of-window clusters are diagnostic only.
  const bool decoded = sample && (offset_ms_ || debug) && decode(*sample->cloud,points);
  if (debug) {
    if (sample) debug->nearest_ms = (sample->stamp-stamp)*1000;
    debug->points = points.size();
    debug->status = !sample ? "no_cluster" : !offset_ms_ ? "time_gate" :
                    !decoded ? "invalid_cloud" : points.empty() ? "empty_cloud" : "ready";
    for (const auto& c : cars) {
      Comparison row;
      for (const auto& p : points) {
        double distance = std::hypot(c.ray.x-p.x,c.ray.y-p.y);
        if (!row.point || distance<row.distance) {
          row.point = p;
          row.distance = distance;
        }
      }
      row.reason = !valid(c.ray) ? "outside_field" :
                   !offset_ms_ || points.empty() ? debug->status :
                   !tracks && c.score<(c.identity>=10 ? 0.40 : 0.30) ? "low_score" :
                   row.distance>gate ? "distance_gate" : "assignment_conflict";
      debug->comparisons.push_back(row);
    }
  }
  if (!offset_ms_ || cars.empty() || !decoded || points.empty()) return out;

  // Track IDs are unbounded. Compress only this frame's IDs for the assignment mask.
  std::vector<int> keys;
  if (tracks) {
    for (const auto& c : cars)
      if (std::find(keys.begin(),keys.end(),c.track)==keys.end()) keys.push_back(c.track);
    assert(keys.size()<=10 && "Detector returns at most ten cars");
  }
  std::vector<bool> used(points.size());
  // Each box has exactly one identity. Iterate clusters once in each pass.
  // A descending identity mask prevents assigning the same cluster twice.
  for (bool gray : {false,true}) {
    if (tracks && gray) break;
    const int states = tracks ? (1 << keys.size()) : (gray ? 32 : 1024);
    std::vector<Choice> dp(states);
    dp[0].cost = 0;
    int best = 0;
    for (size_t j=0; j<points.size(); ++j) {
      if (used[j]) continue;
      for (int mask=states-1; mask>=0; --mask) {
        if (!std::isfinite(dp[mask].cost)) continue;
        for (size_t i=0; i<cars.size(); ++i) {
          const auto& c = cars[i];
          int id = tracks ? int(std::find(keys.begin(),keys.end(),c.track)-keys.begin())
                          : c.identity - (gray ? 10 : 0);
          if (id<0 || id>=(gray?5:10) || (mask & (1<<id)) ||
              c.track<0 || c.box>=positions.size() || !valid(c.ray) ||
              !(c.score >= (tracks ? 0.0 : (gray?0.40:0.30)) && c.score<=1)) continue;
          double d = std::hypot(c.ray.x-points[j].x,c.ray.y-points[j].y);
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
      if (debug) {
        auto& row = debug->comparisons[dp[best].cars[id]];
        row.reason = "matched";
        row.point = points[j];
        row.distance = std::hypot(c.ray.x-points[j].x,c.ray.y-points[j].y);
      }
      auto p = points[j];
      if (blue) p = {28-p.x,15-p.y,p.z};
      positions[c.box] = p;
      auto& det = out.detections.emplace_back();
      det.header = out.header;
      det.id = std::to_string(c.track);
      auto& result = det.results.emplace_back();
      result.hypothesis.class_id = tracks ? "track_" + det.id : std::string(1,"BRG"[c.identity/5])+"12347"[id%5];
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
