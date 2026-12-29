#pragma once

#include <memory>

#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace drone_perception {

class DepthProjection {
 public:
  /// Valid optical-axis depth interval in metres. Scale applies only to 16UC1.
  DepthProjection(double min_depth_m, double max_depth_m, double metres_per_unit);

  /// Project a rectified, time-matched pair into its optical frame, preserving
  /// pixel indices. Invalid points are NaN. Invalid frames throw invalid_argument.
  std::unique_ptr<sensor_msgs::msg::PointCloud2> project(
    const sensor_msgs::msg::Image &image, const sensor_msgs::msg::CameraInfo &info) const;

 private:
  double min_depth_m_;
  double max_depth_m_;
  double metres_per_unit_;
};

}  // namespace drone_perception
