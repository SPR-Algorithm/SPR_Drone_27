#pragma once

#include <drone_interfaces/msg/local_trajectory.hpp>
#include <drone_interfaces/msg/planner_status.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <octomap_msgs/msg/octomap.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <bspline_opt/bspline_optimizer.h>

/// @brief Plan from the current EKF2 pose in local odom (ENU, metres).
class Preview {
 public:
  explicit Preview(const rclcpp::Node::SharedPtr &node);

 private:
  using Pose = geometry_msgs::msg::PoseStamped;
  using Map = octomap_msgs::msg::Octomap;
  using Status = drone_interfaces::msg::PlannerStatus;
  using Trajectory = drone_interfaces::msg::LocalTrajectory;
  using Cloud = sensor_msgs::msg::PointCloud2;
  using Markers = visualization_msgs::msg::MarkerArray;
  using Vec = Eigen::Vector3d;

  void onMap(const Map &msg);
  void onGoal(const Pose &msg);
  void onPose(const Pose &msg);
  /// Drain the depth-one pose queue before checking freshness on the single executor.
  void refreshPose();
  bool fresh() const;
  /// A new map may revoke the current trajectory, never restart its clock.
  void checkRemaining();
  void plan();
  /// Only READY may publish points.
  void publish(uint8_t state, const std::string &reason, Trajectory trajectory = Trajectory());
  /// Live occupancy shows the same vertical voxel band as GridMap::column.
  void drawMap(const Trajectory &trajectory);
  Markers draw(const Trajectory &trajectory);
  /// Validate the entire time-scaled cubic, including the final third.
  Trajectory sample(const Eigen::MatrixXd &control, double dt, const Vec &origin);

  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<Map>::SharedPtr maps_;
  rclcpp::Subscription<Pose>::SharedPtr goals_, poses_;
  rclcpp::TimerBase::SharedPtr watchdog_;
  rclcpp::Publisher<Status>::SharedPtr status_;
  rclcpp::Publisher<Trajectory>::SharedPtr output_;
  rclcpp::Publisher<Cloud>::SharedPtr occupied_, blocked_;
  rclcpp::Publisher<Markers>::SharedPtr markers_;

  GridMap::Ptr grid_ = std::make_shared<GridMap>();
  ego_planner::SwarmTrajData no_peers_;
  ego_planner::BsplineOptimizer optimizer_;
  Vec start_ = Vec::Zero(), goal_ = Vec::Zero();
  std::string frame_;
  double goal_limit_m_ = 8.0;
  Trajectory active_;
  int64_t pose_ns_ = 0, map_ns_ = 0;
  bool have_goal_ = false;
  uint64_t sequence_ = 0;
  double max_speed_, max_acc_;
};
