#include "drone_control/offboard.hpp"
#include "drone_control/visual_odometry.hpp"
#include <algorithm>
#include <stdexcept>

namespace drone_control {
using namespace std::chrono_literals;

Offboard::Offboard() : Node("offboard") {
  const int domain = std::atoi(env("ROS_DOMAIN_ID").c_str());
  if (domain <= 0 || domain == 93 || get_parameter("use_sim_time").as_bool()) {
    throw std::runtime_error("Offboard requires an isolated host-clock domain");
  }
  uav_id_ = declare_parameter("uav_id", 0);
  checkVehicleId(uav_id_, get_namespace());
  const auto task = declare_parameter<std::string>("task", "hover");
  if (task != "hover" && task != "mission") {
    throw std::runtime_error("Unknown Offboard task");
  }
  fused_ = declare_parameter("fused", false) || task == "mission";

  const auto qos = rclcpp::SensorDataQoS().keep_last(1);
  if (fused_) {
    inputs_.push_back(create_subscription<Sync>(topic<Sync>("out/timesync_status"), qos,
      [this](const Sync &m) {
        if (m.source_protocol == Sync::SOURCE_PROTOCOL_DDS && m.estimated_offset < 0 &&
            m.timestamp > sync_.timestamp) {
          sync_ = m;
          sync_received_ = steadySeconds();
        }
      }));
  }
  inputs_.push_back(create_subscription<Pose>("vio/poseimu", qos, [this](const Pose &m) { onPose(m); }));
  for (const auto *name : {"vio/points_msckf", "vio/points_slam"}) {
    inputs_.push_back(create_subscription<Cloud>(name, qos, [this](const Cloud &m) {
      if (hasFeatures(m)) {
        feature_us_ = std::max(feature_us_, micros(m.header.stamp));
      }
    }));
  }
  inputs_.push_back(create_subscription<Status>(topic<Status>("out/vehicle_status"), qos,
    [this](const Status &m) { onStatus(m); }));
  inputs_.push_back(create_subscription<Local>(topic<Local>("out/vehicle_local_position"), qos,
    [this](const Local &m) { onLocal(m); }));
  inputs_.push_back(create_subscription<Land>(topic<Land>("out/vehicle_land_detected"), qos,
    [this](const Land &m) {
      if (m.timestamp > land_.timestamp) {
        land_ = m;
        land_received_ = steadySeconds();
      }
    }));
  inputs_.push_back(create_subscription<Flags>(topic<Flags>("out/estimator_status_flags"), qos,
    [this](const Flags &m) {
      if (m.timestamp > flags_.timestamp) {
        flags_ = m;
        flags_received_ = steadySeconds();
      }
    }));
  if (task == "mission") {
    tracker_ = std::make_unique<TrajectoryTracker>(*this, uav_id_);
    inputs_.push_back(create_subscription<Goal>("goal_pose", 1,
      [this](const Goal &m) { onGoal(m, true); }));
    inputs_.push_back(create_subscription<Goal>("spr/goal", 1,
      [this](const Goal &m) { onGoal(m, false); }));
  }
  heartbeat_ = create_publisher<Mode>(topic<Mode>("in/offboard_control_mode"), 1);
  target_ = create_publisher<Setpoint>(topic<Setpoint>("in/trajectory_setpoint"), 1);
  RCLCPP_INFO(get_logger(), "Listening on %s and %s", topic<Status>("out/vehicle_status").c_str(),
              topic<Local>("out/vehicle_local_position").c_str());
  timer_ = create_wall_timer(50ms, [this]() { tick(); });
}

void Offboard::onGoal(const Goal &goal, bool horizontal) {
  if (state_ != State::Hold) {
    RCLCPP_WARN(get_logger(), "Mission: goal ignored, send a fresh goal after HOLD");
    return;
  }
  tracker_->request(goal, horizontal, local_, sensor_ns_);
}

void Offboard::onPose(const Pose &msg) {
  const auto stamp = micros(msg.header.stamp);
  if (state_ == State::Stop || stamp == vio_us_) {
    return;
  }
  if (stamp < vio_us_ || !validPose(msg, fused_)) {
    vio_.reset();
    return waitOrStop("invalid or reversed OpenVINS pose");
  }
  const bool check_jump = state_ == State::Hold;
  if (fused_ && check_jump && vio_ && (visionPosition(msg) - visionPosition(*vio_)).norm() > 0.5) {
    return stop("OpenVINS position discontinuity");
  }
  vio_ = msg;
  vio_us_ = stamp;
  vio_received_ = steadySeconds();
}

void Offboard::onLocal(const Local &msg) {
  const double arrival = steadySeconds();
  if (msg.timestamp <= local_.timestamp) {
    return;
  }
  if (fused_) {
    if (!sync_.timestamp) {
      return;
    }
    // DDS provides host timestamps in microseconds.
    const int64_t sample = msg.timestamp_sample;
    const auto clock = now().nanoseconds() / 1000;
    const auto local_age_us = clock - sample;
    if (sample <= local_us_ || std::abs(local_age_us) >= 100000) {
      return;
    }
    local_us_ = sample;
  }
  local_ = msg;
  local_received_ = arrival;
}

void Offboard::onStatus(const Status &msg) {
  if (uav_id_ && (msg.system_id != uav_id_ || msg.component_id != 1)) {
    return stop("PX4 identity does not match uav_id");
  }
  if (msg.timestamp <= status_.timestamp) {
    return;
  }
  status_ = msg;
  status_received_ = steadySeconds();
  // Latch even a brief exit between consecutive control ticks.
  if (state_ == State::Hold && msg.nav_state != Status::NAVIGATION_STATE_OFFBOARD) {
    stop("left Offboard");
  }
}

bool Offboard::recentStatus(double received_s, double max_age_s) const {
  const double age = steadySeconds() - received_s;
  return received_s > 0 && age >= 0 && age <= max_age_s;
}

bool Offboard::syncReady() const {
  return recentStatus(sync_received_, 2.5) && local_us_ > 0 &&
    std::abs(local_us_ - sensor_ns_ / 1000) < 100000;
}

std::string Offboard::visionError(double now) const {
  const auto stamp = sensor_ns_ / 1000;
  if (!vio_) {
    return "waiting for OpenVINS pose";
  }
  if (now - vio_received_ > 0.25 ||
      stamp - vio_us_ < -50000 || stamp - vio_us_ > 250000) {
    return "stale OpenVINS pose";
  }
  if (!feature_us_ || stamp - feature_us_ < -50000 || stamp - feature_us_ > 500000) {
    return "no recent OpenVINS features";
  }
  return {};
}

std::string Offboard::aidingError(double now) const {
  if (!local_.heading_good_for_control) {
    return "heading not ready";
  }
  if (!flags_.cs_opt_flow || flags_.cs_inertial_dead_reckoning) {
    return "optical flow aiding unavailable";
  }
  if (!(flags_.cs_rng_hgt || flags_.cs_rng_terrain) || flags_.cs_rng_fault ||
      flags_.cs_rng_stuck || !local_.dist_bottom_valid ||
      !(local_.dist_bottom_sensor_bitfield & Local::DIST_BOTTOM_SENSOR_RANGE) ||
      !std::isfinite(local_.dist_bottom) || local_.dist_bottom <= 0) {
    return "range aiding unavailable";
  }
  if (fused_) {
    if (!syncReady()) {
      return "DDS clock mismatch";
    }
    if (!flags_.cs_ev_pos || !flags_.cs_ev_hgt) {
      return "waiting for EKF2 vision position and height fusion";
    }
  }
  return visionError(now);
}

void Offboard::stop(const std::string &reason) {
  if (state_ != State::Stop) {
    state_ = State::Stop;
    RCLCPP_WARN(get_logger(), "STOP: %s. Output disabled until restart.", reason.c_str());
  }
}

void Offboard::waitOrStop(const std::string &reason) {
  if (state_ == State::Stop) {
    return;
  }
  if (state_ == State::Hold) {
    return stop(reason);
  }
  preparing_ns_ = 0;
  if (state_ != State::Wait || waiting_ != reason) {
    state_ = State::Wait;
    waiting_ = reason;
    RCLCPP_INFO(get_logger(), "WAIT: %s", reason.c_str());
  }
}

void Offboard::publish(std::optional<Vec> target, float yaw, std::optional<Vec> speed) {
  Mode heartbeat;
  heartbeat.timestamp = now().nanoseconds() / 1000;
  heartbeat.position = true;
  heartbeat_->publish(heartbeat);
  if (target) {
    Setpoint msg;
    msg.timestamp = heartbeat.timestamp;
    for (int i = 0; i < 3; ++i) {
      msg.position[i] = (*target)[i];
      msg.velocity[i] = speed ? float((*speed)[i]) : NAN;
    }
    msg.acceleration.fill(NAN);
    msg.jerk.fill(NAN);
    msg.yaw = yaw;
    msg.yawspeed = NAN;
    target_->publish(msg);
  }
}

void Offboard::tick() {
  if (state_ == State::Stop) {
    return;
  }
  const auto receipt = steadySeconds();
  // Validate timer continuity and each input independently before producing outputs.
  const double dt = receipt - last_tick_;
  const bool first = !last_tick_;
  last_tick_ = receipt;
  if (!first && dt > 0.25) {
    return waitOrStop("timer stalled");
  }
  const auto stamp = now().nanoseconds();
  if (sensor_ns_ && (stamp <= sensor_ns_ || std::abs((stamp - sensor_ns_) * 1e-9 - dt) > 0.1)) {
    return stop("host clock discontinuity");
  }
  sensor_ns_ = stamp;
  if (!recentStatus(status_received_, 1.0)) {
    return waitOrStop("missing or stale VehicleStatus");
  }
  if (!recentStatus(land_received_, 1.6)) {
    return waitOrStop("missing or stale VehicleLandDetected");
  }
  if (!recentStatus(flags_received_, 1.6)) {
    return waitOrStop("missing or stale EstimatorStatusFlags");
  }
  const double local_age = receipt - local_received_;
  if (!local_received_ || local_age > 0.25) {
    return waitOrStop("missing or stale VehicleLocalPosition");
  }
  if (status_.failsafe || land_.freefall) {
    return waitOrStop("failsafe or freefall");
  }
  if (!local_.xy_valid || !local_.z_valid || !position(local_).allFinite() ||
      !std::isfinite(local_.heading)) {
    return waitOrStop("invalid local position");
  }
  if (count_publishers(heartbeat_->get_topic_name()) > 1 ||
      count_publishers(target_->get_topic_name()) > 1) {
    return stop("another Offboard writer detected");
  }

  if (status_.arming_state != Status::ARMING_STATE_ARMED ||
      land_.landed || land_.maybe_landed || land_.ground_contact) {
    return waitOrStop("waiting for airborne vehicle");
  }
  if (tracker_ && (!local_.v_xy_valid || !local_.v_z_valid || !velocity(local_).allFinite())) {
    return waitOrStop("invalid tracking velocity");
  }
  const auto error = aidingError(receipt);
  if (!error.empty()) {
    return waitOrStop(error);
  }
  // A terrain-only reset changes clearance, not the reference frame of the setpoint.
  const std::array<uint8_t, 3> resets{local_.xy_reset_counter, local_.z_reset_counter,
    local_.heading_reset_counter};
  if (state_ == State::Hold && resets != resets_) {
    return stop("estimator reset");
  }

  if (status_.nav_state == Status::NAVIGATION_STATE_OFFBOARD) {
    if (state_ != State::Ready && state_ != State::Hold) {
      return waitOrStop("start outside Offboard and wait for READY");
    }
    resets_ = resets;
    return hold();
  }
  if (state_ == State::Hold) {
    return stop("left Offboard");
  }
  if (status_.nav_state != Status::NAVIGATION_STATE_POSCTL &&
      status_.nav_state != Status::NAVIGATION_STATE_AUTO_LOITER) {
    return waitOrStop("requires Position or Hold");
  }
  if (!preparing_ns_) {
    preparing_ns_ = sensor_ns_;
    state_ = State::Prepare;
  }
  if (state_ != State::Ready && sensor_ns_ - preparing_ns_ >= 1500000000) {
    state_ = State::Ready;
    RCLCPP_INFO(get_logger(), "READY: waiting for manual Offboard selection");
  }
  publish();
}

void Offboard::hold() {
  TrajectoryTracker::Target target;
  bool finished = false;
  if (tracker_ && state_ == State::Hold) {
    const bool tracking = tracker_->active();
    target = tracker_->step(local_, sensor_ns_);
    finished = tracking && !tracker_->active();
  }
  // Check the old VIO and local position anchors before accepting a new braking hover.
  const auto point = hover_.reference(local_, *vio_, fused_, target.position);
  if (!point) {
    return stop("outside the 0.5 m hover envelope");
  }
  if (state_ != State::Hold) {
    state_ = State::Hold;
    RCLCPP_INFO(get_logger(), "HOLD: %s at t=%.3f s, range %.3f m, yaw %.3f rad",
      fused_ ? "EKF2 EV XY+Z + flow + range" : "flow + range + VIO",
      sensor_ns_ * 1e-9, local_.dist_bottom, local_.heading);
    if (tracker_) {
      tracker_->beginHold(sensor_ns_);
    }
  }
  publish(point, hover_.heading(), target.velocity);
  if (finished) {
    hover_.reset();
  }
}
}  // namespace drone_control

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<drone_control::Offboard>());
  } catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("offboard"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
