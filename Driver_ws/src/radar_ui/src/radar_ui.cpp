#include "radar_ui.hpp"

namespace scheduler {

void Ui::post(const Frame& frame, const std::vector<Box>& boxes) {
  (void)frame;
  (void)boxes;
  // TODO: 把 shared_ptr 和框交给真正的 UI 线程。
}

}  // namespace scheduler
