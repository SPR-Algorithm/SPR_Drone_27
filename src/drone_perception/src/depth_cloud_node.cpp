#include "depth_cloud_node.hpp"

#include <functional>
#include <memory>
#include <stdexcept>

namespace drone_perception {
namespace {

rcl_interfaces::msg::ParameterDescriptor startupOnly() {
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  return descriptor;
}

}  // namespace

DepthCloudNode::DepthCloudNode()
: Node("depth_cloud_node"),
  projection_(declare_parameter("min_depth_m", 0.2, startupOnly()),
              declare_parameter("max_depth_m", 6.0, startupOnly()),
              declare_parameter("metres_per_unit", 0.001, startupOnly())),
  cloud_pub_(create_publisher<Cloud>("depth/points", rclcpp::SensorDataQoS().keep_last(2))),
  image_sub_(this, "depth/image", rmw_qos_profile_sensor_data),
  info_sub_(this, "depth/camera_info", rmw_qos_profile_sensor_data),
  sync_(image_sub_, info_sub_, 5) {
  sync_.registerCallback(std::bind(&DepthCloudNode::onDepth, this,
    std::placeholders::_1, std::placeholders::_2));
}

void DepthCloudNode::onDepth(const Image::ConstSharedPtr &image, const Info::ConstSharedPtr &info) {
  try {
    cloud_pub_->publish(projection_.project(*image, *info));
  } catch (const std::invalid_argument &error) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Dropped depth frame: %s", error.what());
  }
}

}  // namespace drone_perception

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<drone_perception::DepthCloudNode>());
  rclcpp::shutdown();
  return 0;
}
