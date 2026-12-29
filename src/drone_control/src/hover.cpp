#include "drone_control/hover.hpp"
#include "drone_control/visual_odometry.hpp"

namespace drone_control {
std::optional<Vec> Hover::reference(const Local &local, const Pose &vio, bool fused,
                                    const std::optional<Vec> &target) {
  const Vec p = visionPosition(vio);
  if (!anchor_) {
    anchor_ = p;
    local_ = local;
    alignment_ = visionYaw(vio) + local.heading;
  }
  // Reflect Y and Z once. PX4 heading increases clockwise about down.
  const Vec d = p - *anchor_;
  const double c = std::cos(alignment_), s = std::sin(alignment_);
  const Vec vision_delta(c*d.x() + s*d.y(), s*d.x() - c*d.y(), -d.z());
  const Vec ref = position(local_);
  Vec goal = fused ? target.value_or(ref) : ref;
  const Vec local_error = position(local) - goal;
  const Vec vision_error = ref + vision_delta - goal;
  if (!(local_error.norm() <= 0.5 && vision_error.norm() <= 0.5)) {
    return std::nullopt;
  }
  // Only blend horizontal feedback. A change in ground clearance is not a Z error.
  if (!fused) {
    goal.head<2>() += 0.5 * (local_error - vision_error).head<2>();
  }
  return goal;
}
}  // namespace drone_control
