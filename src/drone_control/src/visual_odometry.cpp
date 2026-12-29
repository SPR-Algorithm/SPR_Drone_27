#include "drone_control/visual_odometry.hpp"

namespace drone_control {
namespace {
double norm(const geometry_msgs::msg::Quaternion &q) {
  return std::hypot(std::hypot(q.w, q.x), std::hypot(q.y, q.z));
}
}  // namespace

bool validPose(const Pose &pose, bool check_attitude) {
  if (pose.header.frame_id != "global" || !visionPosition(pose).allFinite() ||
      !(std::abs(norm(pose.pose.pose.orientation) - 1.0) <= 0.01)) {
    return false;
  }
  for (int i = 0; i < 3; ++i) {
    const auto p = pose.pose.covariance[7 * i];
    const auto a = pose.pose.covariance[7 * (i + 3)];
    if (!(p >= 0 && p <= 0.25) || (check_attitude && !(a >= 0 && std::isfinite(a)))) {
      return false;
    }
  }
  return true;
}

double visionYaw(const Pose &pose) {
  const auto &q = pose.pose.pose.orientation;
  return std::atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z));
}

Eigen::Vector2d horizontalOffset(const Pose &pose, const Local &local) {
  const auto &p = pose.pose.pose.position;
  const double angle = local.heading + visionYaw(pose);
  const double c = std::cos(angle), s = std::sin(angle);
  return {c * local.x + s * local.y - p.x, -s * local.x + c * local.y + p.y};
}

Odometry visualOdometry(const Pose &pose, int64_t sample_us, int64_t publish_us,
                        const Eigen::Vector2d &offset) {
  const auto &p = pose.pose.pose.position;
  const auto &q = pose.pose.pose.orientation;
  const double n = norm(q);
  Odometry out;
  out.timestamp = publish_us;
  out.timestamp_sample = sample_us;
  out.pose_frame = Odometry::POSE_FRAME_FRD;
  out.position = {float(p.x + offset.x()), float(-p.y + offset.y()), float(-p.z)};
  // Rotate both world and body by pi about X. Diagonal variances are unchanged.
  out.q = {float(q.w / n), float(q.x / n), float(-q.y / n), float(-q.z / n)};
  for (int i = 0; i < 3; ++i) {
    out.position_variance[i] = pose.pose.covariance[7 * i];
    out.orientation_variance[i] = pose.pose.covariance[7 * (i + 3)];
  }
  out.velocity_frame = Odometry::VELOCITY_FRAME_UNKNOWN;
  out.velocity.fill(NAN);
  out.angular_velocity.fill(NAN);
  out.velocity_variance.fill(NAN);
  return out;
}
}  // namespace drone_control
