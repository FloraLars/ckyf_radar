#pragma once
#include "pipeline_types.hpp"
#include <array>

namespace tracking {

// Fixed-camera BoT-SORT subset, without GMC or appearance embeddings.
class BotSort {
 public:
  static constexpr float low_score = 0.1f;
  // One ID per detection. -1 means no confirmed observation this frame.
  std::vector<int> update(const std::vector<scheduler::Box>& boxes);
  void reset() { tracks_.clear(); first_ = true; }

 private:
  struct Axis {
    float position, velocity, pp, pv, vv;
    void predict(float scale);
    void correct(float value, float scale);
  };
  struct Track {
    int id, missed;
    bool confirmed;
    std::array<Axis, 4> state;  // cx, cy, width, height with independent velocities
    scheduler::Box predict();
    void correct(const scheduler::Box& box);
  };
  std::vector<Track> tracks_;
  int next_id_ = 1;
  bool first_ = true;
};

}  // namespace tracking
