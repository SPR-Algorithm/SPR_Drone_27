#pragma once

#include <memory>
#include <unordered_map>

#include <Eigen/Core>
#include <octomap/OcTree.h>

/// @brief EGO private grid interface backed by one OctoMap snapshot.
class GridMap {
 public:
  using Ptr = std::shared_ptr<GridMap>;
  void reset(std::shared_ptr<octomap::OcTree> tree);
  double getResolution() const { return 0.10; }
  /// Unknown, non-finite and out-of-range coordinates are blocked.
  bool getInflateOccupancy(const Eigen::Vector3d &position);
  enum class Cell { Free, Unknown, Occupied };
  static constexpr int kMargin = 2;  // Cells on each side, in all three axes.
  /// Vertical part of the clearance check, shared by the planner and the RViz slice.
  Cell column(const octomap::OcTreeKey &center) const;
  /// Check the whole safety margin. Occupied takes precedence over unknown.
  Cell classify(const Eigen::Vector3d &position);
  const octomap::OcTree *tree() const { return tree_.get(); }

 private:
  std::shared_ptr<octomap::OcTree> tree_;
  std::unordered_map<octomap::OcTreeKey, Cell, octomap::OcTreeKey::KeyHash> cache_;
};
