#include "occupancy_node.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

#include <octomap_msgs/conversions.h>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace drone_perception {
namespace {

using namespace std::chrono_literals;
using Cloud = sensor_msgs::msg::PointCloud2;

rcl_interfaces::msg::ParameterDescriptor startupOnly() {
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  return descriptor;
}

bool isOrganizedXYZ(const Cloud &c) {
  if (c.is_bigendian || c.point_step != 12 || c.fields.size() != 3 ||
      !c.width || !c.height || c.row_step != 12ULL * c.width ||
      c.data.size() != static_cast<std::size_t>(c.row_step) * c.height) {
    return false;
  }
  for (std::size_t i = 0; i < 3; ++i) {
    const auto &f = c.fields[i];
    if (f.name != std::string(1, "xyz"[i]) || f.offset != i * 4 ||
        f.datatype != sensor_msgs::msg::PointField::FLOAT32 || f.count != 1) {
      return false;
    }
  }
  return true;
}

double resolution(double value) {
  if (!std::isfinite(value) || value < 0.02 || value > 1.0) {
    throw std::invalid_argument("resolution_m must be in [0.02, 1]");
  }
  return value;
}

}  // namespace

OccupancyNode::OccupancyNode()
: Node("occupancy_node"),
  fixed_frame_(declare_parameter("fixed_frame", "odom", startupOnly())),
  slice_z_(declare_parameter("slice_z_m", 0.25, startupOnly())),
  stride_(declare_parameter("pixel_stride", 4, startupOnly())),
  integration_period_(declare_parameter("integration_period_s", 0.2, startupOnly())),
  publish_period_(declare_parameter("publish_period_s", 0.5, startupOnly())),
  tree_(resolution(declare_parameter("resolution_m", 0.1, startupOnly()))),
  buffer_(get_clock()), listener_(buffer_, this, false) {
  if (fixed_frame_.empty() || stride_ < 1 || !std::isfinite(slice_z_) ||
      !std::isfinite(integration_period_) || integration_period_ <= 0 ||
      !std::isfinite(publish_period_) || publish_period_ <= 0) {
    throw std::invalid_argument("Invalid occupancy parameters");
  }
  initializeFreeBox();
  observations_pub_ = create_publisher<Cloud>("map/observations", rclcpp::SensorDataQoS().keep_last(1));
  const auto qos = rclcpp::QoS(1).transient_local();
  tree_pub_ = create_publisher<TreeMsg>("map/octomap", qos);
  slice_pub_ = create_publisher<Grid>("map/slice", qos);
  occupied_pub_ = create_publisher<Marker>("map/occupied", qos);
  const auto depth_qos = rclcpp::SensorDataQoS().keep_last(2);
  cloud_sub_ = create_subscription<Cloud>("depth/points", depth_qos,
    [this](Cloud::ConstSharedPtr cloud) { receive(std::move(cloud)); });
  // TF may arrive after the cloud. Keep one sample without blocking the executor.
  timer_ = create_wall_timer(10ms, [this]() { integratePending(); });
}

void OccupancyNode::initializeFreeBox() {
  const auto bounds = declare_parameter<std::vector<double>>(
    "initial_free_box_m", std::vector<double>{}, startupOnly());
  if (bounds.empty()) {
    return;
  }
  const int id = declare_parameter("uav_id", 0, startupOnly());
  const auto expected = id ? "uav" + std::to_string(id) + "/odom" : "odom";
  if (id < 0 || id > 4 || fixed_frame_ != expected || bounds.size() != 6) {
    throw std::invalid_argument("initial_free_box_m requires six bounds in odom");
  }
  // Require whole voxels so rounding cannot extend the confirmed volume.
  const double step = tree_.getResolution();
  std::array<int, 6> edge{};
  for (std::size_t i = 0; i < edge.size(); ++i) {
    const double index = bounds[i] / step;
    if (!std::isfinite(index) || std::abs(index) > 32767 ||
        std::abs(index - std::round(index)) > 1e-6) {
      throw std::invalid_argument("initial_free_box_m must align with the OctoMap grid");
    }
    edge[i] = static_cast<int>(std::round(index));
  }
  std::int64_t cells = 1;
  for (int i = 0; i < 3; ++i) {
    if (edge[i] >= edge[i + 3]) {
      throw std::invalid_argument("initial_free_box_m requires min < max on every axis");
    }
    cells *= edge[i + 3] - edge[i];
  }
  if (cells > 1000000) {
    throw std::invalid_argument("initial_free_box_m exceeds one million voxels");
  }
  for (int x = edge[0]; x < edge[3]; ++x) {
    for (int y = edge[1]; y < edge[4]; ++y) {
      for (int z = edge[2]; z < edge[5]; ++z) {
        // A single miss lets the first depth hit override this prior.
        tree_.updateNode((x + 0.5) * step, (y + 0.5) * step, (z + 0.5) * step, false, true);
      }
    }
  }
  RCLCPP_INFO(get_logger(), "Initialized %ld free voxels in fixed odom bounds", static_cast<long>(cells));
}

void OccupancyNode::receive(Cloud::ConstSharedPtr cloud) {
  if (cloud->header.stamp.sec < 0) {
    return;
  }
  const auto stamp = rclcpp::Time(cloud->header.stamp).nanoseconds();
  if (stamp <= 0 || cloud->header.frame_id.empty() || cloud->header.frame_id == fixed_frame_ ||
      !isOrganizedXYZ(*cloud)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Expected a stamped optical XYZ cloud");
    return;
  }
  if (last_fused_ns_ - stamp > 1000000000LL) {
    RCLCPP_WARN(get_logger(), "Time moved backwards, starting an empty map");
    tree_.clear();
    pending_.reset();
    last_fused_ns_ = last_published_ns_ = 0;
  }
  if (pending_ || (last_fused_ns_ && (stamp - last_fused_ns_) * 1e-9 < integration_period_)) {
    return;
  }
  pending_ = std::move(cloud);
  deadline_ = std::chrono::steady_clock::now() + 500ms;
  integratePending();
}

void OccupancyNode::integratePending() {
  if (!pending_) {
    return;
  }
  tf2::Transform pose;
  try {
    const auto &h = pending_->header;
    const auto sample_time = tf2_ros::fromRclcpp(rclcpp::Time(h.stamp));
    const auto tf = buffer_.lookupTransform(fixed_frame_, h.frame_id, sample_time);
    tf2::fromMsg(tf.transform, pose);
  } catch (const tf2::TransformException &error) {
    if (std::chrono::steady_clock::now() >= deadline_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Skipping cloud: %s", error.what());
      pending_.reset();
    }
    return;
  }

  const auto cloud = std::move(pending_);
  const auto &p = pose.getOrigin();
  const octomap::point3d origin(p.x(), p.y(), p.z());
  octomap::OcTreeKey key;
  if (!std::isfinite(p.x()) || !std::isfinite(p.y()) || !std::isfinite(p.z()) ||
      !tree_.coordToKeyChecked(origin, key)) {
    return;
  }
  octomap::Pointcloud scan;
  for (std::size_t v = 0; v < cloud->height; v += stride_) {
    for (std::size_t u = 0; u < cloud->width; u += stride_) {
      float xyz[3];
      std::memcpy(xyz, cloud->data.data() + v * cloud->row_step + u * cloud->point_step, 12);
      if (!std::isfinite(xyz[0]) || !std::isfinite(xyz[1]) ||
          !std::isfinite(xyz[2]) || xyz[2] <= 0) {
        continue;
      }
      const auto hit = pose * tf2::Vector3(xyz[0], xyz[1], xyz[2]);
      const octomap::point3d point(hit.x(), hit.y(), hit.z());
      if (tree_.coordToKeyChecked(point, key)) {
        scan.push_back(point);
      }
    }
  }
  if (scan.size() == 0) {
    return;
  }
  if (observations_pub_->get_subscription_count()) {
    publishObservations(scan, cloud->header.stamp);
  }
  // Deduplicate endpoints per scan, raycast from the optical center. Lazy
  // updates keep every leaf at the configured resolution for the cube list.
  tree_.insertPointCloud(scan, origin, -1.0, true, true);
  last_fused_ns_ = rclcpp::Time(cloud->header.stamp).nanoseconds();
  if (!last_published_ns_ || (last_fused_ns_ - last_published_ns_) * 1e-9 >= publish_period_) {
    publishMap(cloud->header.stamp);
    last_published_ns_ = last_fused_ns_;
  }
}

void OccupancyNode::publishObservations(
    const octomap::Pointcloud &scan, const builtin_interfaces::msg::Time &stamp) {
  Cloud msg;
  msg.header.frame_id = fixed_frame_;
  msg.header.stamp = stamp;
  msg.height = 1;
  msg.is_dense = true;
  sensor_msgs::PointCloud2Modifier fields(msg);
  fields.setPointCloud2FieldsByString(1, "xyz");
  fields.resize(scan.size());
  sensor_msgs::PointCloud2Iterator<float> x(msg, "x");
  for (const auto &point : scan) {
    x[0] = point.x();
    x[1] = point.y();
    x[2] = point.z();
    ++x;
  }
  observations_pub_->publish(msg);
}

void OccupancyNode::publishMap(const builtin_interfaces::msg::Time &stamp) {
  tree_.updateInnerOccupancy();
  TreeMsg msg;
  msg.header.frame_id = fixed_frame_;
  msg.header.stamp = stamp;
  // Send the planning input before traversing the tree for optional RViz layers.
  if (octomap_msgs::binaryMapToMsg(tree_, msg)) {
    tree_pub_->publish(msg);
  }
  Marker occupied;
  occupied.header = msg.header;
  occupied.ns = "occupied";
  occupied.type = Marker::CUBE_LIST;
  occupied.pose.orientation.w = 1.0;
  const double step = tree_.getResolution();
  occupied.scale.x = occupied.scale.y = occupied.scale.z = step;
  occupied.color.a = 1.0f;

  Grid grid;
  grid.header = msg.header;
  grid.info.resolution = step;
  grid.info.origin.orientation.w = 1;
  double x0, y0, z0, x1, y1, z1;
  tree_.getMetricMin(x0, y0, z0);
  tree_.getMetricMax(x1, y1, z1);
  grid.info.origin.position.x = x0;
  grid.info.origin.position.y = y0;
  grid.info.origin.position.z = slice_z_;
  grid.info.width = std::lround((x1 - x0) / step);
  grid.info.height = std::lround((y1 - y0) / step);
  const auto cells = static_cast<std::size_t>(grid.info.width) * grid.info.height;
  if (cells > 16000000) {
    RCLCPP_ERROR(get_logger(), "Slice too large. Check TF and map resolution");
    return;
  }
  grid.data.assign(cells, -1);
  const auto layer = std::floor(slice_z_ / step);
  for (auto it = tree_.begin_leafs(); it != tree_.end_leafs(); ++it) {
    const bool hit = tree_.isNodeOccupied(*it);
    if (std::floor(it.getZ() / step) == layer) {
      const auto col = static_cast<std::size_t>((it.getX() - x0) / step);
      const auto row = static_cast<std::size_t>((it.getY() - y0) / step);
      if (row < grid.info.height && col < grid.info.width) {
        grid.data[row * grid.info.width + col] = hit ? 100 : 0;
      }
    }
    if (hit) {
      geometry_msgs::msg::Point point;
      point.x = it.getX();
      point.y = it.getY();
      point.z = it.getZ();
      occupied.points.push_back(point);
      const float h = std::clamp(point.z / 2.5, 0.0, 1.0);
      std_msgs::msg::ColorRGBA color;
      color.r = 0.08f + 0.92f * h;
      color.g = 0.65f - 0.25f * h;
      color.b = 0.85f - 0.75f * h;
      color.a = 1.0f;
      occupied.colors.push_back(color);
    }
  }
  slice_pub_->publish(grid);
  occupied_pub_->publish(occupied);
}

}  // namespace drone_perception

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<drone_perception::OccupancyNode>());
  rclcpp::shutdown();
  return 0;
}
