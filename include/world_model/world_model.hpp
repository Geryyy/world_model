#pragma once
#include "block.hpp"
#include "pose_update.hpp"
#include "query.hpp"
#include "data_association.hpp"
#include <unordered_map>
#include <memory>

namespace wm {

class WorldModel
{
public:
  explicit WorldModel(std::unique_ptr<DataAssociation> assoc);

  void process_update(const PoseUpdate& update);
  void tick(double now);

  void set_block_state(const std::string& id, BlockState state);

  std::vector<BlockView> query(const Query& q) const;

private:
  std::unordered_map<std::string, Block> blocks_;
  std::unique_ptr<DataAssociation> association_;

  bool is_update_allowed(const Block& b,
                         const PoseUpdate& u) const;

  void spawn_block(const PoseUpdate& update);
  void apply_update(Block& b, const PoseUpdate& u);
};

} // namespace wm
