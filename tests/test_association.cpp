#include <cassert>
#include <iostream>
#include <unordered_map>

#include "world_model/data_association.hpp"
#include "world_model/pose_math.hpp"
#include "world_model/block.hpp"
#include "world_model/pose_update.hpp"

using namespace wm;

// ------------------------------------------------------------
// Helpers
// ------------------------------------------------------------

static PoseBelief make_pose(
  const Eigen::Vector3d& t,
  const Eigen::Vector3d& rpy,
  double pos_sigma = 0.01,
  double rot_sigma = 0.01)
{
  PoseBelief p;
  p.mean = Eigen::Isometry3d::Identity();

  Eigen::AngleAxisd rx(rpy.x(), Eigen::Vector3d::UnitX());
  Eigen::AngleAxisd ry(rpy.y(), Eigen::Vector3d::UnitY());
  Eigen::AngleAxisd rz(rpy.z(), Eigen::Vector3d::UnitZ());

  p.mean.linear() = (rz * ry * rx).toRotationMatrix();
  p.mean.translation() = t;

  p.cov.setZero();
  p.cov.block<3,3>(0,0) =
    pos_sigma * pos_sigma * Eigen::Matrix3d::Identity();
  p.cov.block<3,3>(3,3) =
    rot_sigma * rot_sigma * Eigen::Matrix3d::Identity();

  return p;
}

static Block make_block(
  const std::string& id,
  const Eigen::Vector3d& t)
{
  Block b;
  b.id = id;
  b.object_class = "concrete_block";
  b.pose = make_pose(t, Eigen::Vector3d::Zero());
  b.state = BlockState::FREE;
  b.existence_prob = 1.0;
  return b;
}

// ------------------------------------------------------------
// Tests
// ------------------------------------------------------------

void test_single_match()
{
  std::cout << "[TEST] single match\n";

  std::unordered_map<std::string, Block> blocks;
  blocks["A"] = make_block("A", {0.0, 0.0, 0.0});
  blocks["B"] = make_block("B", {1.0, 0.0, 0.0});

  PoseUpdate u;
  u.estimator_id = "vision";
  u.object_class = "concrete_block";
  u.pose = make_pose({0.05, 0.0, 0.0}, {0.0, 0.0, 0.0});

  NearestNeighborAssociation assoc;
  auto match = assoc.associate(u, blocks);

  assert(match.has_value());
  assert(*match == "A");
}

void test_no_match_far_away()
{
  std::cout << "[TEST] no match (far away)\n";

  std::unordered_map<std::string, Block> blocks;
  blocks["A"] = make_block("A", {0.0, 0.0, 0.0});

  PoseUpdate u;
  u.estimator_id = "vision";
  u.object_class = "concrete_block";
  u.pose = make_pose({5.0, 0.0, 0.0}, {0.0, 0.0, 0.0});

  NearestNeighborAssociation assoc;
  auto match = assoc.associate(u, blocks);

  assert(!match.has_value());
}

void test_ambiguous_match()
{
  std::cout << "[TEST] ambiguous match\n";

  std::unordered_map<std::string, Block> blocks;
  blocks["A"] = make_block("A", {0.0, 0.0, 0.0});
  blocks["B"] = make_block("B", {0.1, 0.0, 0.0});

  PoseUpdate u;
  u.estimator_id = "vision";
  u.object_class = "concrete_block";
  u.pose = make_pose({0.05, 0.0, 0.0}, {0.0, 0.0, 0.0},
                     0.2, 0.2); // large uncertainty

  NearestNeighborAssociation assoc;
  auto match = assoc.associate(u, blocks);

  // Ambiguous → reject
  assert(!match.has_value());
}

void test_state_gating()
{
  std::cout << "[TEST] state gating\n";

  std::unordered_map<std::string, Block> blocks;
  Block b = make_block("A", {0.0, 0.0, 0.0});
  b.state = BlockState::GRASPED;
  blocks["A"] = b;

  PoseUpdate u;
  u.estimator_id = "vision";
  u.object_class = "concrete_block";
  u.pose = make_pose({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0});

  NearestNeighborAssociation assoc;
  auto match = assoc.associate(u, blocks);

  // GRASPED blocks must not accept vision updates
  assert(!match.has_value());
}

// ------------------------------------------------------------
// Main
// ------------------------------------------------------------

int main()
{
  test_single_match();
  test_no_match_far_away();
  test_ambiguous_match();
  test_state_gating();

  std::cout << "All association tests passed ✅\n";
  return 0;
}
