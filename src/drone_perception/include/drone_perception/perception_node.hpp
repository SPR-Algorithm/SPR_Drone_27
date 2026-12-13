#pragma once

#include <drone_interfaces/msg/estimator_status.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/node.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "drone_perception/map_snapshot.hpp"

namespace drone_perception {

class PerceptionNode : public rclcpp::Node {
 public:
  static constexpr char kDepth[] = "depth/image";
  static constexpr char kCameraInfo[] = "depth/camera_info";
  static constexpr char kOdometry[] = "odometry";
  static constexpr char kEstimatorStatus[] = "estimator_status";

  explicit PerceptionNode(const rclcpp::NodeOptions &options);
  MapSnapshot snapshot() const;

 private:
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
  rclcpp::Subscription<drone_interfaces::msg::EstimatorStatus>::SharedPtr status_sub_;
};

}  // namespace drone_perception
