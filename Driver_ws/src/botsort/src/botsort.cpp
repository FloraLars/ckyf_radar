#include "botsort/botsort.hpp"
#include <algorithm>
#include <limits>

namespace tracking {
using scheduler::Box;
namespace {
constexpr float high_score = 0.25f;
constexpr int buffer_frames = 30;
float sq(float x) { return x*x; }

std::array<float,4> xywh(const Box& b) {
  return {(b.x1+b.x2)/2, (b.y1+b.y2)/2, b.x2-b.x1, b.y2-b.y1};
}

float iou(const Box& a, const Box& b) {
  float w = std::max(0.f, std::min(a.x2,b.x2)-std::max(a.x1,b.x1));
  float h = std::max(0.f, std::min(a.y2,b.y2)-std::max(a.y1,b.y1));
  return w*h / ((a.x2-a.x1)*(a.y2-a.y1)+(b.x2-b.x1)*(b.y2-b.y1)-w*h);
}

// Rectangular Hungarian assignment. Each detection can also choose a dummy column.
std::vector<int> assign(const std::vector<std::vector<float>>& cost, float limit) {
  int n = cost.size(), m = cost.front().size() + n;
  std::vector<double> u(n+1), v(m+1);
  std::vector<int> owner(m+1), prev(m+1), result(n, -1);
  for (int i=1; i<=n; ++i) {
    owner[0] = i;
    int j = 0;
    std::vector<double> slack(m+1, std::numeric_limits<double>::infinity());
    std::vector<bool> used(m+1);
    do {
      used[j] = true;
      int row = owner[j], next = 0;
      for (int k=1; k<=m; ++k) {
        if (used[k]) continue;
        double value = k <= m-n ? cost[row-1][k-1] : limit + 1e-7;
        double d = value - u[row] - v[k];
        if (d < slack[k]) { slack[k] = d; prev[k] = j; }
        if (slack[k] < slack[next]) next = k;
      }
      double delta = slack[next];
      for (int k=0; k<=m; ++k) {
        if (used[k]) { u[owner[k]] += delta; v[k] -= delta; }
        else slack[k] -= delta;
      }
      j = next;
    } while (owner[j]);
    do {
      owner[j] = owner[prev[j]];
      j = prev[j];
    } while (j);
  }
  for (int j=1; j<=m-n; ++j)
    if (owner[j] && cost[owner[j]-1][j-1] <= limit) result[owner[j]-1] = j-1;
  return result;
}
}  // namespace

// Independent 2x2 covariance blocks of the constant-velocity XYWH filter.
void BotSort::Axis::predict(float scale) {
  position += velocity;
  pp += 2*pv + vv + sq(scale/20);
  pv += vv;
  vv += sq(scale/160);
}

void BotSort::Axis::correct(float value, float scale) {
  float innovation = value - position;
  float variance = pp + sq(scale/20);
  position += pp / variance * innovation;
  velocity += pv / variance * innovation;
  vv -= pv * pv / variance;
  pv *= 1 - pp / variance;
  pp *= 1 - pp / variance;
}

Box BotSort::Track::predict() {
  if (missed) state[2].velocity = state[3].velocity = 0;
  for (int k=0; k<4; ++k) state[k].predict(state[2+k%2].position);
  float x = state[0].position, y = state[1].position;
  float w = state[2].position = std::max(1.f, state[2].position);
  float h = state[3].position = std::max(1.f, state[3].position);
  return {x-w/2, y-h/2, x+w/2, y+h/2};
}

void BotSort::Track::correct(const Box& box) {
  auto z = xywh(box);
  for (int k=0; k<4; ++k) state[k].correct(z[k], state[2+k%2].position);
  missed = 0;
  confirmed = true;
}

std::vector<int> BotSort::update(const std::vector<Box>& boxes) {
  std::vector<int> ids(boxes.size(), -1);
  std::vector<Box> predicted;
  for (auto& t : tracks_) predicted.push_back(t.predict());
  std::vector<bool> matched(tracks_.size());
  std::vector<int> high, low;
  for (size_t i=0; i<boxes.size(); ++i) {
    const auto& b = boxes[i];
    if (b.x2 <= b.x1 || b.y2 <= b.y1 || !(b.score > low_score)) continue;
    (b.score >= high_score ? high : low).push_back(i);
  }

  auto match = [&](std::vector<int>& candidates, bool confirmed, bool fuse, float limit) {
    if (candidates.empty()) return;
    std::vector<int> available;
    for (size_t j=0; j<tracks_.size(); ++j)
      if (!matched[j] && tracks_[j].confirmed == confirmed && (fuse || !tracks_[j].missed))
        available.push_back(j);
    if (available.empty()) return;
    std::vector<std::vector<float>> costs;
    for (int i : candidates) {
      costs.emplace_back();
      for (int j : available)
        costs.back().push_back(1 - iou(boxes[i], predicted[j]) * (fuse ? boxes[i].score : 1.f));
    }
    auto pairs = assign(costs, limit);
    for (size_t k=0; k<pairs.size(); ++k) {
      if (pairs[k] < 0) continue;
      int i = candidates[k], j = available[pairs[k]];
      tracks_[j].correct(boxes[i]);
      ids[i] = tracks_[j].id;
      matched[j] = true;
    }
    candidates.erase(std::remove_if(candidates.begin(), candidates.end(),
        [&](int i) { return ids[i] >= 0; }), candidates.end());
  };
  match(high, true, true, 0.8f);
  match(low, true, false, 0.5f);
  match(high, false, true, 0.7f);

  for (size_t j=0; j<tracks_.size(); ++j)
    if (!matched[j]) ++tracks_[j].missed;
  tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(), [](const Track& t) {
    return t.missed > buffer_frames || (!t.confirmed && t.missed);
  }), tracks_.end());
  for (int i : high) {
    Track t{next_id_++, 0, first_, {}};
    auto z = xywh(boxes[i]);
    for (int k=0; k<4; ++k) {
      float scale = std::max(1.f, z[2+k%2]);
      t.state[k] = {z[k], 0, sq(scale/10), 0, sq(scale/16)};
    }
    if (first_) ids[i] = t.id;
    tracks_.push_back(t);
  }
  first_ = false;
  return ids;
}
}  // namespace tracking
