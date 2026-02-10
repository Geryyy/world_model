#pragma once
#include "types.hpp"

namespace wm {

struct PoseUpdate
{
  std::string estimator_id;
  std::string object_class;

  PoseBelief pose;
  double timestamp = 0.0;
};

} // namespace wm
