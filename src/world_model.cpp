#include "world_model/world_model.hpp"
#include "world_model/pose_math.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace wm
{

// ============================================================
// Constructor
// ============================================================

WorldModel::WorldModel(std::unique_ptr<DataAssociation> assoc)
: association_(std::move(assoc))
{
  if (!association_)
    throw std::runtime_error("WorldModel: association must not be null");
}

// ============================================================
// Public API
// ============================================================

void WorldModel::process_update(const PoseUpdate& update)
{
  // Try to associate update with an existing block
  std::optional<std::string> match_id =
    association_->associate(update, blocks_);

  if (match_id.has_value())
  {
    auto it = blocks_.find(*match_id);
    if (it == blocks_.end())
      return;

    Block& block = it->second;

    if (!is_update_allowed(block, update))
      return;

    apply_update(block, update);
  }
  else
  {
    // No association → create new block
    spawn_block(update);
  }
}

void WorldModel::tick(double now)
{
  for (auto it = blocks_.begin(); it != blocks_.end(); )
  {
    Block& b = it->second;

    // ----------------------------------------------------------
    // Existence probability decay
    // ----------------------------------------------------------
    if (b.state == BlockState::FREE)
    {
      b.existence_prob -= 0.01;
    }

    // Assembled blocks are persistent
    if (b.state == BlockState::ASSEMBLED)
    {
      b.existence_prob = 1.0;
    }

    // Clamp
    b.existence_prob =
      std::max(0.0, std::min(1.0, b.existence_prob));

    // ----------------------------------------------------------
    // Deletion condition
    // ----------------------------------------------------------
    if (b.existence_prob < 0.2)
    {
      it = blocks_.erase(it);
    }
    else
    {
      ++it;
    }
  }
}

void WorldModel::set_block_state(
  const std::string& id,
  BlockState state)
{
  auto it = blocks_.find(id);
  if (it == blocks_.end())
    return;

  it->second.state = state;

  // Optional state-entry behavior
  if (state == BlockState::ASSEMBLED)
  {
    it->second.existence_prob = 1.0;
  }
}

// ============================================================
// Query interface
// ============================================================

std::vector<BlockView>
WorldModel::query(const Query& q) const
{
  std::vector<BlockView> result;

  for (const auto& [id, block] : blocks_)
  {
    // ----------------------------------------------------------
    // State filter
    // ----------------------------------------------------------
    if (q.state.has_value() &&
        block.state != *q.state)
      continue;

    // ----------------------------------------------------------
    // Class filter
    // ----------------------------------------------------------
    if (q.object_class.has_value() &&
        block.object_class != *q.object_class)
      continue;

    // ----------------------------------------------------------
    // Existence probability
    // ----------------------------------------------------------
    if (block.existence_prob < q.min_existence_prob)
      continue;

    // ----------------------------------------------------------
    // Pose entropy (optional)
    // ----------------------------------------------------------
    if (block.pose.cov.determinant() > 0.0)
    {
      double entropy =
        0.5 * std::log(
          std::pow(2.0 * M_PI * M_E, 6) *
          block.pose.cov.determinant()
        );

      if (entropy > q.max_pose_entropy)
        continue;
    }

    // ----------------------------------------------------------
    // Build view
    // ----------------------------------------------------------
    BlockView view;
    view.id = id;
    view.object_class = block.object_class;
    view.state = block.state;
    view.pose = block.pose;
    view.existence_prob = block.existence_prob;

    result.push_back(view);
  }

  return result;
}

// ============================================================
// Private helpers
// ============================================================

bool WorldModel::is_update_allowed(
  const Block& b,
  const PoseUpdate& u) const
{
  if (b.state == BlockState::FREE)
  {
    return u.estimator_id == "vision" ||
           u.estimator_id.find("vision") != std::string::npos;
  }

  if (b.state == BlockState::GRASPED)
  {
    return u.estimator_id == "graph" ||
           u.estimator_id.find("graph") != std::string::npos;
  }

  // ASSEMBLED
  return false;
}

void WorldModel::spawn_block(const PoseUpdate& update)
{
  static std::size_t counter = 0;

  Block b;
  b.id = "block_" + std::to_string(counter++);
  b.object_class = update.object_class;
  b.pose = update.pose;
  b.state = BlockState::FREE;
  b.existence_prob = 0.4;
  b.confirmations = 1;
  b.last_update_time = update.timestamp;
  b.last_estimator = update.estimator_id;

  blocks_.emplace(b.id, std::move(b));
}

void WorldModel::apply_update(
  Block& b,
  const PoseUpdate& u)
{
  // ----------------------------------------------------------
  // Fuse pose (generic Gaussian fusion on SE(3))
  // ----------------------------------------------------------
  Eigen::Isometry3d T_err =
    b.pose.mean.inverse() * u.pose.mean;

  Eigen::Matrix<double,6,1> delta = se3_log(T_err);

  Eigen::Matrix<double,6,6> S =
    b.pose.cov + u.pose.cov;

  // Use LDLT instead of explicit inverse (Eigen-safe)
  Eigen::LDLT<Eigen::Matrix<double, 6, 6>> ldlt(S);
  if (ldlt.info() != Eigen::Success)
  {
      // Numerical issue → skip update
      return;
  }

  Eigen::Matrix<double,6,6> K =
  ldlt.solve(b.pose.cov.transpose()).transpose();

  Eigen::Matrix<double,6,1> delta_update = K * delta;

  // Update mean
  b.pose.mean = b.pose.mean * se3_exp(delta_update);

  // Update covariance
  Eigen::Matrix<double,6,6> I =
    Eigen::Matrix<double,6,6>::Identity();

  b.pose.cov = (I - K) * b.pose.cov;

  // ----------------------------------------------------------
  // Bookkeeping
  // ----------------------------------------------------------
  b.last_update_time = u.timestamp;
  b.confirmations++;
  b.existence_prob =
    std::min(1.0, b.existence_prob + 0.1);
  b.last_estimator = u.estimator_id;
}

} // namespace wm
