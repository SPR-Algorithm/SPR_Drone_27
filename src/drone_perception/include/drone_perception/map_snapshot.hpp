#pragma once

#include <cstdint>
#include <memory>

#include <std_msgs/msg/header.hpp>

#include "drone_perception/local_map.hpp"

namespace drone_perception {

// In-process handoff. header identifies the odom frame and the latest depth
// sample on the ROS clock. The map is read-only for this estimator reset.
struct MapSnapshot {
  std_msgs::msg::Header header{};
  std::uint32_t estimator_reset_counter{};
  std::shared_ptr<const LocalMap> map;
};

}  // namespace drone_perception
