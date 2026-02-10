#pragma once
#include "types.hpp"

namespace wm {

struct Block
{
  std::string id;
  std::string object_class;

  PoseBelief pose;
  BlockState state = BlockState::FREE;

  double existence_prob = 0.5;
  int confirmations = 0;
  double last_update_time = 0.0;

  std::string last_estimator;
};

} // namespace wm
