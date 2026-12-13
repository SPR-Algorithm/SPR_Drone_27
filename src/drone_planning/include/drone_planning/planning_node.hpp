#pragma once

#include <drone_interfaces/msg/estimator_status.hpp>
#include <drone_interfaces/msg/local_trajectory.hpp>
#include <drone_interfaces/msg/planner_status.hpp>
#include <drone_perception/map_snapshot.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/node.hpp>

namespace drone_planning {

class PlanningNode : public rclcpp::Node {
 public:
  static constexpr char kOdometry[] = "odometry";
  static constexpr char kEstimatorStatus[] = "estimator_status";
  static constexpr char kGoal[] = "goal";
  static constexpr char kTrajectory[] = "local_trajectory";
  static constexpr char kPlannerStatus[] = "planner_status";

  explicit PlanningNode(const rclcpp::NodeOptions &options);
  void setMap(const drone_perception::MapSnapshot &snapshot);

 private:
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
  rclcpp::Subscription<drone_interfaces::msg::EstimatorStatus>::SharedPtr estimator_status_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Publisher<drone_interfaces::msg::LocalTrajectory>::SharedPtr trajectory_pub_;
  rclcpp::Publisher<drone_interfaces::msg::PlannerStatus>::SharedPtr planner_status_pub_;
};

}  // namespace drone_planning
