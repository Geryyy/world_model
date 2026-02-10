#pragma once
#include <Eigen/Dense>
#include <string>

namespace wm {

struct PoseBelief
{
  Eigen::Isometry3d mean = Eigen::Isometry3d::Identity();
  Eigen::Matrix<double,6,6> cov =
    Eigen::Matrix<double,6,6>::Identity();
};

enum class BlockState
{
  FREE,
  GRASPED,
  ASSEMBLED
};

} // namespace wm
