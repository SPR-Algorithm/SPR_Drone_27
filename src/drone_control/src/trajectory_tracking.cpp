#include "drone_control/trajectory_tracking.hpp"
#include <algorithm>

namespace drone_control {
namespace {
template<class T>
Vec ned(const T &enu) { return {enu.y, enu.x, -enu.z}; }

int64_t ns(const builtin_interfaces::msg::Time &stamp) {
  return int64_t(stamp.sec) * 1000000000 + stamp.nanosec;
}
int64_t offset(const drone_interfaces::msg::TrajectoryPoint &p) {
  return rclcpp::Duration(p.time_from_start).nanoseconds();
}
}  // namespace

TrajectoryTracker::TrajectoryTracker(rclcpp::Node &node, int uav_id)
: logger_(node.get_logger()), frame_(uav_id ? "uav" + std::to_string(uav_id) + "/odom" : "odom") {
  request_ = node.create_publisher<Goal>("spr/track_goal", 1);
  // Volatile subscriptions never replay a previously latched plan.
  path_sub_ = node.create_subscription<Path>("spr/trajectory", 1,
    [this](Path::ConstSharedPtr msg) { onPath(msg); });
  status_sub_ = node.create_subscription<StatusMsg>("spr/planner_status", 5,
    [this](StatusMsg::ConstSharedPtr msg) { onStatus(msg); });
}

void TrajectoryTracker::beginHold(int64_t now) {
  available_ = now;
  RCLCPP_INFO(logger_, "Mission: waiting for an explicit RViz goal");
}

void TrajectoryTracker::request(Goal goal, bool horizontal, const Local &local, int64_t now) {
  const auto stamp = ns(goal.header.stamp);
  if (!available_ || braking_ || goal_ || stamp < available_ || stamp > now + 50000000 ||
      now - stamp > 500000000) {
    RCLCPP_WARN(logger_, "Mission: goal ignored, send a fresh goal after HOLD");
    return;
  }
  if (!(velocity(local).norm() < 0.15)) {
    RCLCPP_WARN(logger_, "Mission: wait for a stationary hover");
    return;
  }
  auto &p = goal.pose.position;
  if (horizontal) {
    p.z = -local.z;
  }
  if (goal.header.frame_id != frame_ || !ned(p).allFinite()) {
    RCLCPP_WARN(logger_, "Mission: expected a finite goal in %s", frame_.c_str());
    return;
  }
  goal_ = ned(p);
  requested_ = now;
  path_.reset();
  ready_.reset();
  reason_.clear();
  request_->publish(goal);
  RCLCPP_INFO(logger_, "Mission: requested goal ENU (%.2f, %.2f, %.2f) m", p.x, p.y, p.z);
}

void TrajectoryTracker::onPath(Path::ConstSharedPtr msg) {
  const auto stamp = ns(msg->header.stamp);
  if (!goal_ || stamp < requested_ - 50000000) {
    return;
  }
  if (!msg->trajectory_id || msg->points.empty()) {
    if (!active_ || stamp < end_) {
      reason_ = "empty or revoked trajectory";
    }
  } else if (active_) {
    reason_ = "unexpected replacement trajectory";
  } else {
    path_ = msg;
  }
}

void TrajectoryTracker::onStatus(StatusMsg::ConstSharedPtr msg) {
  const auto stamp = ns(msg->header.stamp);
  if (!goal_ || stamp < requested_ - 50000000) {
    return;
  }
  if (msg->state == StatusMsg::READY && msg->header.frame_id == frame_) {
    // Pair the original READY stamp exactly before accepting subsequent map rechecks.
    if (ready_ && ready_->trajectory_id != msg->trajectory_id) {
      reason_ = "conflicting trajectory acknowledgements";
    } else if (active_ || !ready_) {
      ready_ = msg;
    }
  } else if (active_ && msg->state == StatusMsg::IDLE && stamp >= end_) {
    return;
  } else if (msg->state != StatusMsg::PLANNING) {
    reason_ = msg->message.empty() ? "planner unavailable" : msg->message;
  }
}

bool TrajectoryTracker::validate(const Local &local, int64_t now) {
  start_ = ns(path_->header.stamp);
  end_ = ns(path_->valid_until);
  const auto &points = path_->points;
  if (path_->header.frame_id != frame_ || path_->estimator_reset_counter ||
      now < start_ || now - start_ > 250000000 || now >= end_ || end_ - start_ > 90000000000LL ||
      points.size() < 2 || points.size() > 7000 || ready_->trajectory_id != path_->trajectory_id ||
      ready_->header.stamp != path_->header.stamp) {
    return false;
  }
  for (size_t i = 0; i < points.size(); ++i) {
    const auto &p = points[i];
    if (!ned(p.position).allFinite() || !(ned(p.velocity).norm() <= 0.50001) ||
        !(ned(p.acceleration).norm() <= 0.60001) || p.time_from_start.nanosec >= 1000000000) {
      return false;
    }
    if (i) {
      const auto &prev = points[i - 1];
      const auto dt = offset(p) - offset(prev);
      if (dt <= 0 || dt > 51000000 ||
          (ned(p.position) - ned(prev.position)).norm() > 0.50001 * dt * 1e-9 + 1e-6) {
        return false;
      }
    }
  }
  return offset(points.front()) == 0 && start_ + offset(points.back()) == end_ &&
    (ned(points.front().position) - position(local)).norm() <= 0.15 &&
    (ned(points.back().position) - *goal_).norm() <= 0.001 &&
    ned(points.back().velocity).norm() <= 0.001;
}

TrajectoryTracker::Target TrajectoryTracker::finish(
    const Local &local, int64_t now, const std::string &reason) {
  braking_ = active_ && !reason.empty();
  if (active_) {
    hold_ = reason.empty() ? *goal_ : position(local);
  }
  active_ = false;
  goal_.reset();
  settled_ = 0;
  if (braking_) {
    RCLCPP_WARN(logger_, "Mission: %s, braking at current position", reason.c_str());
  } else if (reason.empty()) {
    RCLCPP_INFO(logger_, "ARRIVED: holding goal, ready for another selection");
  } else {
    RCLCPP_WARN(logger_, "Mission: %s, keeping previous hover point", reason.c_str());
  }
  available_ = now;
  return {hold_, {}};
}

bool TrajectoryTracker::settled(bool within_limits, int64_t now) {
  if (!within_limits) {
    settled_ = 0;
    return false;
  }
  if (!settled_) {
    settled_ = now;
  }
  return now - settled_ >= 500000000;
}

TrajectoryTracker::Target TrajectoryTracker::step(const Local &local, int64_t now) {
  if (braking_ && settled(velocity(local).norm() < 0.12, now)) {
    braking_ = false;
    settled_ = 0;
    available_ = now;
    RCLCPP_INFO(logger_, "Mission: holding position, ready for another selection");
  }
  if (!goal_) {
    return {hold_, {}};
  }
  if (!reason_.empty()) {
    return finish(local, now, reason_);
  }
  // At normal expiry hold the endpoint until the vehicle settles.
  if (active_ && now >= end_) {
    if (settled((*goal_ - position(local)).norm() < 0.12 && velocity(local).norm() < 0.12, now)) {
      return finish(local, now);
    }
    if (now - end_ > 4000000000LL) {
      return finish(local, now, "goal did not settle");
    }
    return {goal_, {}};
  }
  if (!active_) {
    if (now - requested_ > 600000000) {
      return finish(local, now, "planner response timeout");
    }
    if (!path_ || !ready_ || now < ns(path_->header.stamp)) {
      return {hold_, {}};
    }
    if (!validate(local, now)) {
      return finish(local, now, "invalid trajectory or READY mismatch");
    }
    active_ = true;
    RCLCPP_INFO(logger_, "TRACK: id=%lu, duration=%.2f s",
                static_cast<unsigned long>(path_->trajectory_id), (end_ - start_) * 1e-9);
  }
  const auto age = now - ns(ready_->header.stamp);
  if (age < -50000000 || age > 1500000000 || now < start_) {
    return finish(local, now, "trajectory clearance lost");
  }
  const auto &points = path_->points;
  const auto elapsed = now - start_;
  const auto next = std::upper_bound(points.begin(), points.end(), elapsed,
    [](int64_t t, const auto &p) { return t < offset(p); });
  const auto &b = *next;
  const auto &a = *(next - 1);
  const double ratio = double(elapsed - offset(a)) / (offset(b) - offset(a));
  const Vec target = (1 - ratio) * ned(a.position) + ratio * ned(b.position);
  if ((target - position(local)).norm() > 0.5) {
    return finish(local, now, "tracking error above 0.5 m");
  }
  return {target, Vec((1 - ratio) * ned(a.velocity) + ratio * ned(b.velocity))};
}
}  // namespace drone_control
