#include "plan_env/grid_map.h"

void GridMap::reset(std::shared_ptr<octomap::OcTree> tree) {
  cache_.clear();
  tree_ = std::move(tree);
}

bool GridMap::getInflateOccupancy(const Eigen::Vector3d &position) {
  return classify(position) != Cell::Free;
}

GridMap::Cell GridMap::classify(const Eigen::Vector3d &position) {
  octomap::OcTreeKey key;
  if (!tree_ || !position.allFinite() || position.cwiseAbs().maxCoeff() > 3276 ||
      !tree_->coordToKeyChecked(position.x(), position.y(), position.z(), key)) {
    return Cell::Occupied;
  }
  auto [entry, inserted] = cache_.emplace(key, Cell::Free);
  if (!inserted) {
    return entry->second;
  }
  for (int dx = -kMargin; dx <= kMargin; ++dx) {
    for (int dy = -kMargin; dy <= kMargin; ++dy) {
      const auto state = column(octomap::OcTreeKey(key[0] + dx, key[1] + dy, key[2]));
      if (state == Cell::Occupied) {
        entry->second = state;
        return state;
      }
      if (state == Cell::Unknown) {
        entry->second = state;
      }
    }
  }
  return entry->second;
}

GridMap::Cell GridMap::column(const octomap::OcTreeKey &center) const {
  if (!tree_) {
    return Cell::Occupied;
  }
  Cell state = Cell::Free;
  for (int dz = -kMargin; dz <= kMargin; ++dz) {
    const auto *cell = tree_->search(octomap::OcTreeKey(center[0], center[1], center[2] + dz));
    if (!cell) {
      state = Cell::Unknown;
    } else if (tree_->isNodeOccupied(cell)) {
      return Cell::Occupied;
    }
  }
  return state;
}
