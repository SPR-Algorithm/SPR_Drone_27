#pragma once

#include <array>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/timesync_status.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_land_detected.hpp>
#include "drone_control/hover.hpp"
#include "drone_control/trajectory_tracking.hpp"

namespace drone_control {
/// @brief Single 20 Hz PX4 writer. Once control is lost, restart is required.
class Offboard : public rclcpp::Node {
 public:
  Offboard();

 private:
  using Land = px4_msgs::msg::VehicleLandDetected;
  using Sync = px4_msgs::msg::TimesyncStatus;
  using Mode = px4_msgs::msg::OffboardControlMode;
  using Setpoint = px4_msgs::msg::TrajectorySetpoint;
  using Goal = TrajectoryTracker::Goal;
  enum class State { Wait, Prepare, Ready, Hold, Stop };

  void onPose(const Pose &msg);
  void onLocal(const Local &msg);
  void onStatus(const Status &msg);
  void onGoal(const Goal &goal, bool horizontal);
  bool recentStatus(double received_s, double max_age_s) const;
  bool syncReady() const;
  std::string visionError(double now) const;
  std::string aidingError(double now) const;
  void tick();
  void hold();
  void waitOrStop(const std::string &reason);
  void stop(const std::string &reason);
  /// Heartbeat only unless position (NED m) is set. Yaw radians, feedforward NED m/s.
  void publish(std::optional<Vec> target = {}, float yaw = NAN, std::optional<Vec> speed = {});

  std::vector<rclcpp::SubscriptionBase::SharedPtr> inputs_;
  rclcpp::Publisher<Mode>::SharedPtr heartbeat_;
  rclcpp::Publisher<Setpoint>::SharedPtr target_;
  rclcpp::TimerBase::SharedPtr timer_;
  State state_ = State::Wait;
  std::string waiting_;
  Hover hover_;
  std::unique_ptr<TrajectoryTracker> tracker_;
  int uav_id_ = 0;
  bool fused_ = false;
  std::array<uint8_t, 3> resets_{};
  int64_t sensor_ns_ = 0, preparing_ns_ = 0;
  double last_tick_ = 0;

  // Low-rate PX4 status receipt times use steadySeconds().
  Status status_;
  Land land_;
  Flags flags_;
  Sync sync_;
  double status_received_ = 0, land_received_ = 0, flags_received_ = 0, sync_received_ = 0;

  // Steady receipt seconds for diagnostics and watchdogs.
  Local local_;
  std::optional<Pose> vio_;
  double local_received_ = 0, vio_received_ = 0;
  int64_t local_us_ = 0, vio_us_ = 0, feature_us_ = 0;
};
}  // namespace drone_control
