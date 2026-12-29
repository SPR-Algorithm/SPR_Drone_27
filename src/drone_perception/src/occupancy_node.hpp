#pragma once

#include <chrono>
#include <cstdint>
#include <string>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <octomap/OcTree.h>
#include <octomap_msgs/msg/octomap.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker.hpp>

namespace drone_perception {

/// Fuse organized XYZ in a fixed frame. A missing transform never clears space.
class OccupancyNode : public rclcpp::Node {
 public:
  OccupancyNode();

 private:
  using Cloud = sensor_msgs::msg::PointCloud2;
  using TreeMsg = octomap_msgs::msg::Octomap;
  using Grid = nav_msgs::msg::OccupancyGrid;
  using Marker = visualization_msgs::msg::Marker;

  /// Seed a newly constructed, empty odom map once. Never reapply after a reset.
  void initializeFreeBox();
  void receive(Cloud::ConstSharedPtr cloud);
  void integratePending();
  /// Display just this frame's sampled hits in the fixed frame, in metres.
  void publishObservations(const octomap::Pointcloud &scan, const builtin_interfaces::msg::Time &stamp);
  void publishMap(const builtin_interfaces::msg::Time &stamp);

  std::string fixed_frame_;
  double slice_z_;
  int stride_;
  double integration_period_;
  double publish_period_;
  octomap::OcTree tree_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;

  Cloud::ConstSharedPtr pending_;
  std::chrono::steady_clock::time_point deadline_;
  std::int64_t last_fused_ns_{0};
  std::int64_t last_published_ns_{0};
  rclcpp::Subscription<Cloud>::SharedPtr cloud_sub_;
  rclcpp::Publisher<Cloud>::SharedPtr observations_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<TreeMsg>::SharedPtr tree_pub_;
  rclcpp::Publisher<Grid>::SharedPtr slice_pub_;
  rclcpp::Publisher<Marker>::SharedPtr occupied_pub_;
};

}  // namespace drone_perception
