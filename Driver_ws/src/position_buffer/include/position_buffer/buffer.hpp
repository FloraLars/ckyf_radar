#pragma once
#include <vision_msgs/msg/detection3_d_array.hpp>
#include <array>
#include <cmath>

namespace positions {
using Frame = vision_msgs::msg::Detection3DArray;
inline constexpr std::array<const char*,3> roles{"main","aux0","aux1"};
inline std::string topic(const std::string& role) {
  return "/radar/" + role + "/positions";
}

inline Frame make_frame(double stamp, bool blue) {
  Frame frame;
  const auto ns = std::llround(stamp * 1e9);
  frame.header.stamp.sec = ns / 1000000000;
  frame.header.stamp.nanosec = ns % 1000000000;
  frame.header.frame_id = blue ? "uwb_blue" : "rm_frame";
  return frame;
}

// Auxiliary cameras do not track objects. Leave the persistent track ID empty.
inline void add_projection(Frame& frame, double x, double y, double z,
                           const std::string& label, double score) {
  if (!(x>=0 && x<=28 && y>=0 && y<=15 && std::isfinite(z))) return;
  auto& det = frame.detections.emplace_back();
  det.header = frame.header;
  auto& result = det.results.emplace_back();
  result.hypothesis.class_id = label;
  result.hypothesis.score = score;
  auto& pose = result.pose.pose;
  pose.position.x = x;
  pose.position.y = y;
  pose.position.z = z;
  pose.orientation.w = 1;
  det.bbox.center = pose;
}

// Single-threaded executor. A null slot means offline/stale, an empty frame means no target.
class Buffer {
 public:
  using Snapshot = std::array<Frame::ConstSharedPtr, roles.size()>;
  explicit Buffer(bool blue, double max_age = 0.3)
      : frame_id_(blue ? "uwb_blue" : "rm_frame"), max_age_(max_age) {}

  bool update(size_t source, Frame::ConstSharedPtr frame, double now) {
    expire(now);
    if (source>=slots_.size() || !frame || frame->header.frame_id!=frame_id_ ||
        !fresh(*frame,now)) return false;
    auto& slot = slots_[source];
    if (slot && time(*slot)>time(*frame)) return false;
    slot = std::move(frame);
    return true;
  }
  Snapshot snapshot(double now) {
    expire(now);
    return slots_;
  }
 private:
  static double time(const Frame& f) {
    return f.header.stamp.sec + f.header.stamp.nanosec * 1e-9;
  }
  bool fresh(const Frame& f, double now) const {
    double age = now-time(f);
    return age>=-0.001 && age<=max_age_;
  }
  void expire(double now) {
    for (auto& slot : slots_) if (slot && !fresh(*slot,now)) slot.reset();
  }
  Snapshot slots_{};
  std::string frame_id_;
  double max_age_;
};
}
