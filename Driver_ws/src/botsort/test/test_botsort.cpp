#include <cassert>
#include "botsort/botsort.hpp"
using radar::Box;
Box car(float x, float score = 0.95f) { return {x, 5, x+80, 80, score}; }

int main() {
  tracking::BotSort tracker;
  auto ids = tracker.update({car(0), car(300)});
  assert(ids[0] > 0 && ids[0] != ids[1]);
  auto reversed = tracker.update({car(295), car(5)});
  assert(reversed[0] == ids[1] && reversed[1] == ids[0]);
  auto low = tracker.update({car(10,0.15f), car(600,0.2f)});
  assert(low[0] == ids[0] && low[1] == -1);
  assert(tracker.update({}).empty());
  assert(tracker.update({car(285)})[0] == ids[1]);
  auto split = tracker.update({car(283),car(280)});
  assert(split[0] != split[1] && (split[0] < 0 || split[1] < 0));
  for (int i=0; i<31; ++i) tracker.update({});
  assert(tracker.update({car(280)})[0] == -1);
  int fresh = tracker.update({car(280)})[0];
  assert(fresh > ids[1]);
  tracker.reset();
  assert(tracker.update({car(280)})[0] > fresh);
  tracker.reset();
  assert(tracker.update({car(10,0.2f)})[0] == -1);
  tracker.reset();
  auto crowded = tracker.update({car(100),car(150)});
  auto next = tracker.update({car(120),car(85)});
  assert(next[0] == crowded[1] && next[1] == crowded[0]);
}
