#pragma once
#include "block.hpp"
#include <optional>
#include <vector>

namespace wm {

struct Query
{
  std::optional<BlockState> state;
  std::optional<std::string> object_class;

  double min_existence_prob = 0.0;
  double max_pose_entropy = 1e9;
};

struct BlockView
{
  std::string id;
  std::string object_class;
  BlockState state;

  PoseBelief pose;
  double existence_prob;
};

} // namespace wm
