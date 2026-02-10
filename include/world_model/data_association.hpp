#pragma once
#include "block.hpp"
#include "pose_update.hpp"
#include <optional>
#include <unordered_map>

namespace wm {

class DataAssociation
{
public:
  virtual ~DataAssociation() = default;

  virtual std::optional<std::string>
  associate(const PoseUpdate& update,
            const std::unordered_map<std::string, Block>& blocks) const = 0;
};

class NearestNeighborAssociation : public DataAssociation
{
public:
  double chi2_threshold = 16.8; // 99% for 6DOF

  std::optional<std::string>
  associate(const PoseUpdate& update,
            const std::unordered_map<std::string, Block>& blocks) const override;
};

} // namespace wm
