#include <Eigen/Core>
#include <Eigen/Geometry>
#include "types.hpp"


// coordinate convention
// xi = [ρ, ω]   ∈ se(3)
// ρ → translation
// ω → axis-angle rotation

namespace wm {

Eigen::Matrix<double,6,1>
se3_log(const Eigen::Isometry3d& T);

Eigen::Isometry3d
se3_exp(const Eigen::Matrix<double,6,1>& xi);

double mahalanobis_distance(
  const PoseBelief& a,
  const PoseBelief& b);

} // namespace wm
