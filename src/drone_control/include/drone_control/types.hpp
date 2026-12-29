#pragma once

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <string>
#include <stdexcept>
#include <type_traits>

#include <Eigen/Core>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <px4_msgs/msg/estimator_status_flags.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace drone_control {
using Vec = Eigen::Vector3d;
using Local = px4_msgs::msg::VehicleLocalPosition;
using Status = px4_msgs::msg::VehicleStatus;
using Flags = px4_msgs::msg::EstimatorStatusFlags;
using Odometry = px4_msgs::msg::VehicleOdometry;
using Pose = geometry_msgs::msg::PoseWithCovarianceStamped;
using Cloud = sensor_msgs::msg::PointCloud2;

/// Steady seconds measure receipt deadlines independently of ROS time.
inline double steadySeconds() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

inline int64_t micros(const builtin_interfaces::msg::Time &stamp) {
  return int64_t(stamp.sec) * 1000000 + stamp.nanosec / 1000;
}

inline std::string env(const char *name) {
  const auto *value = std::getenv(name);
  return value ? value : "";
}

/// Numbered nodes bind the namespace to the PX4 system ID. Zero retains legacy single-flight names.
inline void checkVehicleId(int id, const std::string &ns) {
  if (id < 0 || id > 4 || (id && ns != "/uav" + std::to_string(id)) ||
      (!id && ns.rfind("/uav", 0) == 0)) {
    throw std::invalid_argument("uav_id must match the vehicle namespace");
  }
}

// PX4 only adds the version suffix for messages with a nonzero MESSAGE_VERSION.
template<class T, class = void>
struct Version : std::integral_constant<unsigned, 0> {};
template<class T>
struct Version<T, std::void_t<decltype(T::MESSAGE_VERSION)>>
  : std::integral_constant<unsigned, T::MESSAGE_VERSION> {};

template<class T>
std::string topic(const std::string &name) {
  constexpr auto version = Version<T>::value;
  return "fmu/" + name + (version ? "_v" + std::to_string(version) : "");
}

inline Vec position(const Local &p) { return {p.x, p.y, p.z}; }
inline Vec velocity(const Local &p) { return {p.vx, p.vy, p.vz}; }
inline Vec visionPosition(const Pose &pose) {
  const auto &p = pose.pose.pose.position;
  return {p.x, p.y, p.z};
}
inline bool hasFeatures(const Cloud &cloud) {
  return cloud.header.frame_id == "global" && cloud.width && cloud.height && !cloud.data.empty();
}
}  // namespace drone_control
