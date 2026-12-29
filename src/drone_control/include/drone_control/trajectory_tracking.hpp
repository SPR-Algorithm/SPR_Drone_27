#pragma once

#include <optional>
#include <drone_interfaces/msg/local_trajectory.hpp>
#include <drone_interfaces/msg/planner_status.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include "drone_control/types.hpp"

namespace drone_control {
/// @brief Track one external odom goal. On interruption hold the current NED position.
class TrajectoryTracker {
 public:
  using Goal = geometry_msgs::msg::PoseStamped;
  struct Target {
    std::optional<Vec> position;  // Local NED m, empty to keep the hover anchor.
    std::optional<Vec> velocity;  // NED m/s feedforward only during tracking.
  };
  explicit TrajectoryTracker(rclcpp::Node &node, int uav_id);
  /// Accept goals stamped from this HOLD onward. Times are sensor-clock nanoseconds.
  void beginHold(int64_t now);
  /// External goals are ignored while braking, planning or moving.
  void request(Goal goal, bool horizontal, const Local &local, int64_t now);
  Target step(const Local &local, int64_t now);
  bool active() const { return active_; }

 private:
  using Path = drone_interfaces::msg::LocalTrajectory;
  using StatusMsg = drone_interfaces::msg::PlannerStatus;
  bool settled(bool within_limits, int64_t now);
  void onPath(Path::ConstSharedPtr msg);
  void onStatus(StatusMsg::ConstSharedPtr msg);
  bool validate(const Local &local, int64_t now);
  Target finish(const Local &local, int64_t now, const std::string &reason = "");

  rclcpp::Logger logger_;
  const std::string frame_;
  rclcpp::Publisher<Goal>::SharedPtr request_;
  rclcpp::Subscription<Path>::SharedPtr path_sub_;
  rclcpp::Subscription<StatusMsg>::SharedPtr status_sub_;
  Path::ConstSharedPtr path_;
  StatusMsg::ConstSharedPtr ready_;
  std::optional<Vec> goal_, hold_;
  int64_t available_ = 0, requested_ = 0, start_ = 0, end_ = 0, settled_ = 0;
  bool active_ = false;
  bool braking_ = false;
  std::string reason_;
};
}  // namespace drone_control
