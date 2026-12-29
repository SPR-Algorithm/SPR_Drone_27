#pragma once

#include <optional>
#include "drone_control/types.hpp"

namespace drone_control {
/// @brief Latch a local NED hover reference per takeover or finished path.
class Hover {
 public:
  /// Hold local Z (m, down positive) unless a fused trajectory supplies a target.
  /// Reject a non-finite goal or a local/VIO error above 0.5 m. Terrain may vary.
  std::optional<Vec> reference(const Local &local, const Pose &vio, bool fused,
                               const std::optional<Vec> &target);
  float heading() const { return local_.heading; }
  void reset() { anchor_.reset(); }

 private:
  std::optional<Vec> anchor_;
  Local local_;
  double alignment_ = 0;
};
}  // namespace drone_control
