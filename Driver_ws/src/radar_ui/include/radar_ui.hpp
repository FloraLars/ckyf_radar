#pragma once

#include "pipeline_types.hpp"

namespace scheduler {

class Ui {
 public:
  void post(const Frame& frame, const std::vector<Box>& boxes);
};

}  // namespace scheduler
