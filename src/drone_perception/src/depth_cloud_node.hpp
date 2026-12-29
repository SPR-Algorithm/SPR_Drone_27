#pragma once

#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <rclcpp/rclcpp.hpp>

#include "drone_perception/depth_projection.hpp"

namespace drone_perception {

/// Publish optical-frame XYZ only for exact image/intrinsics timestamp pairs.
class DepthCloudNode : public rclcpp::Node {
 public:
  DepthCloudNode();

 private:
  using Image = sensor_msgs::msg::Image;
  using Info = sensor_msgs::msg::CameraInfo;
  using Cloud = sensor_msgs::msg::PointCloud2;
  void onDepth(const Image::ConstSharedPtr &image, const Info::ConstSharedPtr &info);

  DepthProjection projection_;
  rclcpp::Publisher<Cloud>::SharedPtr cloud_pub_;
  message_filters::Subscriber<Image> image_sub_;
  message_filters::Subscriber<Info> info_sub_;
  message_filters::TimeSynchronizer<Image, Info> sync_;
};

}  // namespace drone_perception
