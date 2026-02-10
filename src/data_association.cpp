#include "world_model/data_association.hpp"
#include "world_model/pose_math.hpp"

#include <Eigen/Dense>
#include <cmath>
#include <limits>

namespace wm
{

std::optional<std::string>
NearestNeighborAssociation::associate(
  const PoseUpdate& update,
  const std::unordered_map<std::string, Block>& blocks) const
{
  std::optional<std::string> best_id;
  double best_score = -std::numeric_limits<double>::infinity();
  double second_best_score = -std::numeric_limits<double>::infinity();

  for (const auto& [id, block] : blocks)
  {
    // ------------------------------------------------------------
    // 1. Object class gating
    // ------------------------------------------------------------
    if (!update.object_class.empty() &&
        block.object_class != update.object_class)
    {
      continue;
    }

    // ------------------------------------------------------------
    // 2. State gating
    // (FREE blocks only – higher-level logic enforces this policy)
    // ------------------------------------------------------------
    if (block.state != BlockState::FREE)
    {
      continue;
    }

    // ------------------------------------------------------------
    // 3. Compute relative pose error in se(3)
    // ------------------------------------------------------------
    Eigen::Isometry3d T_err =
      block.pose.mean.inverse() * update.pose.mean;

    Eigen::Matrix<double, 6, 1> delta = se3_log(T_err);

    // ------------------------------------------------------------
    // 4. Innovation covariance
    // ------------------------------------------------------------
    Eigen::Matrix<double,6,6> S =
      block.pose.cov + update.pose.cov;

    // Use LDLT instead of inverse()
    Eigen::LDLT<Eigen::Matrix<double,6,6>> ldlt(S);
    if (ldlt.info() != Eigen::Success)
      continue;

    // ------------------------------------------------------------
    // 5. Mahalanobis distance
    // ------------------------------------------------------------
    double d2 = delta.transpose() * ldlt.solve(delta);

    // Hard gating
    if (d2 > chi2_threshold)
      continue;

    // ------------------------------------------------------------
    // 6. Likelihood score
    // ------------------------------------------------------------
    double score = std::exp(-0.5 * d2);

    if (score > best_score)
    {
      second_best_score = best_score;
      best_score = score;
      best_id = id;
    }
    else if (score > second_best_score)
    {
      second_best_score = score;
    }
  }

  // ------------------------------------------------------------
  // 7. Ambiguity rejection
  // ------------------------------------------------------------
  if (!best_id.has_value())
    return std::nullopt;

  // If two candidates are similarly likely → reject
  constexpr double ambiguity_ratio = 1.5;
  if (second_best_score > 0.0 &&
      best_score / second_best_score < ambiguity_ratio)
  {
    return std::nullopt;
  }

  return best_id;
}

} // namespace wm
