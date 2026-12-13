#pragma once

#include <drone_interfaces/msg/estimator_status.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/node.hpp>

namespace drone_localization {

// Declaration only. No odometry or estimator health is published yet.
class LocalizationNode : public rclcpp::Node {
 public:
  static constexpr char kOpenVinsOdometry[] = "/ov_msckf/odomimu";
  static constexpr char kOdometry[] = "/spr/vio/odometry";
  static constexpr char kStatus[] = "/spr/vio/status";

  explicit LocalizationNode(const rclcpp::NodeOptions &options);

 private:
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr openvins_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_pub_;
  rclcpp::Publisher<drone_interfaces::msg::EstimatorStatus>::SharedPtr status_pub_;
};

}  // namespace drone_localization
