#include <cassert>
#include <iostream>

#include "world_model/world_model.hpp"
#include "world_model/data_association.hpp"
#include "world_model/pose_math.hpp"

using namespace wm;

// ------------------------------------------------------------
// Helpers
// ------------------------------------------------------------

static PoseBelief make_pose(
  const Eigen::Vector3d& t,
  double sigma = 0.01)
{
  PoseBelief p;
  p.mean = Eigen::Isometry3d::Identity();
  p.mean.translation() = t;

  p.cov.setZero();
  p.cov.block<3,3>(0,0) =
    sigma * sigma * Eigen::Matrix3d::Identity();
  p.cov.block<3,3>(3,3) =
    sigma * sigma * Eigen::Matrix3d::Identity();

  return p;
}

static PoseUpdate make_update(
  const Eigen::Vector3d& t,
  double time)
{
  PoseUpdate u;
  u.estimator_id = "vision";
  u.object_class = "concrete_block";
  u.pose = make_pose(t);
  u.timestamp = time;
  return u;
}

// ------------------------------------------------------------
// Tests
// ------------------------------------------------------------

void test_spawn_and_persist()
{
  std::cout << "[TEST] spawn and persist\n";

  WorldModel wm(
    std::make_unique<NearestNeighborAssociation>());

  // First observation → spawn
  wm.process_update(make_update({0.0, 0.0, 0.0}, 0.0));

  auto blocks = wm.query({});
  assert(blocks.size() == 1);
  assert(blocks[0].existence_prob > 0.0);

  // Tick without updates → should still exist
  for (int i = 0; i < 10; ++i)
    wm.tick(0.1 * i);

  blocks = wm.query({});
  assert(blocks.size() == 1);
}

void test_decay_and_removal()
{
  std::cout << "[TEST] decay and removal\n";

  WorldModel wm(
    std::make_unique<NearestNeighborAssociation>());

  wm.process_update(make_update({0.0, 0.0, 0.0}, 0.0));

  // Let it decay until removal
  for (int i = 0; i < 200; ++i)
    wm.tick(0.1 * i);

  auto blocks = wm.query({});
  assert(blocks.empty());
}

void test_reinforcement_by_updates()
{
  std::cout << "[TEST] reinforcement by updates\n";

  WorldModel wm(
    std::make_unique<NearestNeighborAssociation>());

  // Repeated updates near same pose
  for (int i = 0; i < 5; ++i)
  {
    wm.process_update(make_update({0.01, 0.0, 0.0}, 0.1 * i));
    wm.tick(0.1 * i);
  }

  auto blocks = wm.query({});
  assert(blocks.size() == 1);
  assert(blocks[0].existence_prob > 0.6);
}

void test_no_duplicate_spawn()
{
  std::cout << "[TEST] no duplicate spawn\n";

  WorldModel wm(
    std::make_unique<NearestNeighborAssociation>());

  wm.process_update(make_update({0.0, 0.0, 0.0}, 0.0));
  wm.process_update(make_update({0.01, 0.0, 0.0}, 0.1));
  wm.process_update(make_update({0.02, 0.0, 0.0}, 0.2));

  auto blocks = wm.query({});
  assert(blocks.size() == 1);
}

void test_assembled_block_is_immortal()
{
  std::cout << "[TEST] assembled block is immortal\n";

  WorldModel wm(
    std::make_unique<NearestNeighborAssociation>());

  wm.process_update(make_update({0.0, 0.0, 0.0}, 0.0));

  auto blocks = wm.query({});
  assert(blocks.size() == 1);

  std::string id = blocks[0].id;

  // Mark as assembled
  wm.set_block_state(id, BlockState::ASSEMBLED);

  // Let time pass
  for (int i = 0; i < 500; ++i)
    wm.tick(0.1 * i);

  blocks = wm.query({});
  assert(blocks.size() == 1);
  assert(blocks[0].state == BlockState::ASSEMBLED);
  assert(blocks[0].existence_prob == 1.0);
}

// ------------------------------------------------------------
// Main
// ------------------------------------------------------------

int main()
{
  test_spawn_and_persist();
  test_decay_and_removal();
  test_reinforcement_by_updates();
  test_no_duplicate_spawn();
  test_assembled_block_is_immortal();

  std::cout << "All persistence tests passed ✅\n";
  return 0;
}
