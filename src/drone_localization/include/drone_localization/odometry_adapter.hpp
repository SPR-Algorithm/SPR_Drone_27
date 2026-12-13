#pragma once

#include <nav_msgs/msg/odometry.hpp>

namespace drone_localization {

// Draft frame convention. OpenVINS reports the IMU pose in global and twist in imu.
// The output refers to the base_link origin, with twist in FLU (m/s, rad/s).
// Preserve the IMU sample stamp on the ROS clock when transforming the estimate.
class OdometryAdapter {
 public:
  static constexpr char kParentFrame[] = "odom";
  static constexpr char kChildFrame[] = "base_link";

  nav_msgs::msg::Odometry adapt(const nav_msgs::msg::Odometry &openvins) const;
};

}  // namespace drone_localization
