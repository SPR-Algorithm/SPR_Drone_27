#include "drone_control/vision_input.hpp"

namespace drone_control {
using namespace std::chrono_literals;

VisionInput::VisionInput() : Node("vision_input") {
  uav_id_ = declare_parameter("uav_id", 0);
  checkVehicleId(uav_id_, get_namespace());
  const int domain = std::atoi(env("ROS_DOMAIN_ID").c_str());
  if (!declare_parameter("publish_vision", false) || get_parameter("use_sim_time").as_bool() ||
      domain <= 0 || domain == 93) {
    throw std::runtime_error("Live vision requires explicit opt-in and an isolated host-clock domain");
  }
  const auto qos = rclcpp::SensorDataQoS();
  output_ = create_publisher<Odometry>(topic<Odometry>("in/vehicle_visual_odometry"), 1);
  inputs_.push_back(create_subscription<Status>(topic<Status>("out/vehicle_status"), qos,
    [this](const Status &m) { onStatus(m); }));
  inputs_.push_back(create_subscription<Local>(topic<Local>("out/vehicle_local_position"), qos,
    [this](const Local &m) { local_ = m; }));
  inputs_.push_back(create_subscription<Flags>(topic<Flags>("out/estimator_status_flags"), qos,
    [this](const Flags &m) { onFlags(m); }));
  inputs_.push_back(create_subscription<Diagnostics>("spr/diagnostics", qos,
    [this](const Diagnostics &m) { onSync(m); }));
  for (const auto *name : {"vio/points_msckf", "vio/points_slam"}) {
    inputs_.push_back(create_subscription<Cloud>(name, qos, [this](const Cloud &m) {
      if (hasFeatures(m)) {
        feature_us_ = micros(m.header.stamp);
      }
    }));
  }
  inputs_.push_back(create_subscription<Pose>("vio/poseimu", qos,
    [this](const Pose &m) { onPose(m); }));
  watchdog_ = create_wall_timer(50ms, [this]() {
    if (offset_ && steadySeconds() - received_ > 0.25) {
      stop("visual input stalled");
    }
  });
  RCLCPP_INFO(get_logger(), "EV: waiting for disarmed PX4, IMU sync and live OpenVINS");
}

void VisionInput::stop(const char *reason) {
  if (!stopped_) {
    RCLCPP_ERROR(get_logger(), "EV stopped until restart: %s", reason);
    stopped_ = true;
  }
}

void VisionInput::onStatus(const Status &msg) {
  if (uav_id_ && (msg.system_id != uav_id_ || msg.component_id != 1)) {
    return stop("PX4 identity does not match uav_id");
  }
  const int64_t age = now().nanoseconds() / 1000 - int64_t(msg.timestamp);
  if (age < -50000 || age > 1000000) {
    return;
  }
  if (!disarmed_seen_ && msg.arming_state != Status::ARMING_STATE_DISARMED) {
    return stop("start before arming");
  }
  disarmed_seen_ = true;
  status_us_ = msg.timestamp;
}

void VisionInput::onFlags(const Flags &msg) {
  flags_us_ = msg.timestamp;
  if (!offset_ && (msg.cs_ev_pos || msg.cs_ev_hgt || msg.cs_ev_vel || msg.cs_ev_yaw)) {
    stop("PX4 already has an external vision source");
  }
}

void VisionInput::onSync(const Diagnostics &msg) {
  for (const auto &status : msg.status) {
    if (status.name != "px4_bridge/imu") {
      continue;
    }
    bool synced = false;
    std::string segment;
    for (const auto &kv : status.values) {
      if (kv.key == "segment_id") {
        segment = kv.value;
      } else if (kv.key == "sync_ready") {
        synced = kv.value == "True";
      }
    }
    const bool ready = synced && !segment.empty() && status.level <= status.WARN;
    if (offset_ && (!ready || segment != segment_)) {
      return stop("PX4 IMU sync lost or reset");
    }
    segment_ = segment;
    sync_us_ = ready ? micros(msg.header.stamp) : 0;
  }
}

void VisionInput::onPose(const Pose &msg) {
  if (stopped_) {
    return;
  }
  if (count_publishers(output_->get_topic_name()) > 1) {
    return stop("multiple vision writers");
  }
  const auto sample = micros(msg.header.stamp);
  if (sample == last_us_) {
    return;
  }
  // OpenVINS and PX4 DDS already share the host ROS clock on hardware.
  const auto host = now().nanoseconds() / 1000;
  const auto fresh = [host](int64_t stamp, int64_t limit) {
    return stamp > 0 && host - stamp >= -50000 && host - stamp <= limit;
  };
  if (!disarmed_seen_ || !fresh(status_us_, 1000000) || !fresh(flags_us_, 1600000) ||
      !fresh(sync_us_, 2500000) || !fresh(feature_us_, 500000) || !fresh(sample, 250000) ||
      !validPose(msg) || !fresh(local_.timestamp_sample, 100000) ||
      !local_.heading_good_for_control || !local_.xy_valid || !local_.z_valid ||
      !position(local_).allFinite() || !std::isfinite(local_.heading)) {
    if (offset_) {
      stop("invalid or stale visual, clock or vehicle data");
    }
    return;
  }
  const auto xyz = visionPosition(msg);
  const auto receipt = steadySeconds();
  if (!offset_) {
    offset_ = horizontalOffset(msg, local_);
    RCLCPP_INFO(get_logger(), "EV: sending live OpenVINS to EKF2");
  } else if (sample < last_us_ || sample - last_us_ > 250000 ||
             (xyz - last_xyz_).norm() > 0.5 || receipt - received_ > 0.25) {
    return stop("visual input discontinuity");
  }
  last_us_ = sample;
  last_xyz_ = xyz;
  received_ = receipt;
  output_->publish(visualOdometry(msg, sample, host, *offset_));
}
}  // namespace drone_control

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<drone_control::VisionInput>());
  } catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("vision_input"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
