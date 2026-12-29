#pragma once

#include <optional>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include "drone_control/visual_odometry.hpp"

namespace drone_control {
/// @brief Opt-in host-clock EV input for one continuous PX4 IMU segment. No actuator outputs.
class VisionInput : public rclcpp::Node {
 public:
  VisionInput();

 private:
  using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
  void onStatus(const Status &msg);
  void onFlags(const Flags &msg);
  void onSync(const Diagnostics &msg);
  void onPose(const Pose &msg);
  void stop(const char *reason);

  std::vector<rclcpp::SubscriptionBase::SharedPtr> inputs_;
  rclcpp::Publisher<Odometry>::SharedPtr output_;
  rclcpp::TimerBase::SharedPtr watchdog_;
  Local local_;
  std::string segment_;
  int uav_id_ = 0;
  bool disarmed_seen_ = false, stopped_ = false;
  int64_t status_us_ = 0, flags_us_ = 0, sync_us_ = 0, feature_us_ = 0, last_us_ = 0;
  double received_ = 0;
  std::optional<Eigen::Vector2d> offset_;
  Vec last_xyz_ = Vec::Zero();
};
}  // namespace drone_control
