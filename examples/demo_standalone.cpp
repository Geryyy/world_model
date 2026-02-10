#include <iostream>
#include <iomanip>

#include "world_model/world_model.hpp"
#include "world_model/data_association.hpp"
#include "world_model/pose_math.hpp"

using namespace wm;

// ------------------------------------------------------------
// Helpers
// ------------------------------------------------------------

static PoseBelief make_pose(
  const Eigen::Vector3d& t,
  double sigma = 0.02)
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

static PoseUpdate make_vision_update(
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

static void print_world(
  const WorldModel& wm,
  const std::string& header)
{
  std::cout << "\n=== " << header << " ===\n";

  Query q;
  auto blocks = wm.query(q);

  if (blocks.empty())
  {
    std::cout << "(no blocks)\n";
    return;
  }

  for (const auto& b : blocks)
  {
    const auto& t = b.pose.mean.translation();

    std::cout << "id=" << b.id
              << "  state=";

    switch (b.state)
    {
      case BlockState::FREE:      std::cout << "FREE"; break;
      case BlockState::GRASPED:   std::cout << "GRASPED"; break;
      case BlockState::ASSEMBLED: std::cout << "ASSEMBLED"; break;
    }

    std::cout << "  pos=["
              << std::fixed << std::setprecision(2)
              << t.x() << ", "
              << t.y() << ", "
              << t.z() << "]"
              << "  existence=" << std::setprecision(2)
              << b.existence_prob
              << "\n";
  }
}

// ------------------------------------------------------------
// Demo
// ------------------------------------------------------------

int main()
{
  std::cout << "WorldModel standalone demo\n";

  WorldModel wm(
    std::make_unique<NearestNeighborAssociation>());

  double t = 0.0;

  // ----------------------------------------------------------
  // Phase 1: two blocks appear
  // ----------------------------------------------------------
  wm.process_update(make_vision_update({0.0, 0.0, 0.0}, t));
  wm.process_update(make_vision_update({1.0, 0.0, 0.0}, t));
  print_world(wm, "After initial detections");

  // ----------------------------------------------------------
  // Phase 2: repeated observations reinforce identity
  // ----------------------------------------------------------
  for (int i = 0; i < 5; ++i)
  {
    t += 0.1;
    wm.process_update(make_vision_update({0.02 * i, 0.0, 0.0}, t));
    wm.tick(t);
  }
  print_world(wm, "After repeated observations of block 0");

  // ----------------------------------------------------------
  // Phase 3: one block disappears (occlusion)
  // ----------------------------------------------------------
  for (int i = 0; i < 50; ++i)
  {
    t += 0.1;
    wm.tick(t);
  }
  print_world(wm, "After occlusion (decay)");

  // ----------------------------------------------------------
  // Phase 4: assemble remaining block
  // ----------------------------------------------------------
  auto blocks = wm.query({});
  if (!blocks.empty())
  {
    wm.set_block_state(blocks[0].id, BlockState::ASSEMBLED);
  }
  print_world(wm, "After assembly");

  // ----------------------------------------------------------
  // Phase 5: time passes, assembled block stays
  // ----------------------------------------------------------
  for (int i = 0; i < 200; ++i)
  {
    t += 0.1;
    wm.tick(t);
  }
  print_world(wm, "Final world state");

  std::cout << "\nDemo finished.\n";
  return 0;
}
