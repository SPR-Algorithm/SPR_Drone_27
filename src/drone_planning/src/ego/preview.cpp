#include "preview.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <Eigen/Geometry>

namespace {
template<typename T>
T xyz(const Eigen::Vector3d &p) {
  T msg;
  msg.x = p.x();
  msg.y = p.y();
  msg.z = p.z();
  return msg;
}
}  // namespace

Preview::Preview(const rclcpp::Node::SharedPtr &node) : node_(node) {
  const int id = node_->declare_parameter("uav_id", 0);
  if (id < 0 || id > 4 || (id && node_->get_namespace() != "/uav" + std::to_string(id))) {
    throw std::invalid_argument("uav_id must match the vehicle namespace");
  }
  frame_ = id ? "uav" + std::to_string(id) + "/odom" : "odom";
  poses_ = node_->create_subscription<Pose>("spr/pose", rclcpp::SensorDataQoS().keep_last(1),
    [this](const Pose &msg) { onPose(msg); });
  watchdog_ = node_->create_wall_timer(std::chrono::milliseconds(100), [this]() {
    refreshPose();
    if (grid_->tree() && !fresh()) {
      publish(Status::IDLE, "Waiting for fresh EKF2 pose and depth map");
    }
  });
  optimizer_.setParam(node_);
  max_speed_ = node_->get_parameter("optimization/max_vel").as_double();
  max_acc_ = node_->get_parameter("optimization/max_acc").as_double();
  if (!(max_speed_ > 0 && max_speed_ <= 10 && max_acc_ > 0 && max_acc_ <= 20) ||
      node_->get_parameter("optimization/order").as_int() != 3) {
    throw std::invalid_argument("Expected cubic EGO parameters from planning.yaml");
  }
  optimizer_.setEnvironment(grid_);
  optimizer_.setDroneId(id ? id - 1 : 0);
  optimizer_.setSwarmTrajs(&no_peers_);
  optimizer_.a_star_ = std::make_shared<AStar>();
  optimizer_.a_star_->initGridMap(grid_, Eigen::Vector3i(110, 110, 64));

  const std::string prefix = "spr/";
  const auto qos = rclcpp::QoS(1).transient_local();
  status_ = node_->create_publisher<Status>(prefix + "planner_status", qos);
  output_ = node_->create_publisher<Trajectory>(prefix + "trajectory", qos);
  occupied_ = node_->create_publisher<Cloud>(prefix + "occupied", qos);
  blocked_ = node_->create_publisher<Cloud>(prefix + "blocked", qos);
  markers_ = node_->create_publisher<Markers>(prefix + "preview", qos);
  goals_ = node_->create_subscription<Pose>("spr/track_goal", 1,
    [this](const Pose &msg) { onGoal(msg); });
  maps_ = node_->create_subscription<Map>("spr/map/octomap", qos,
    [this](const Map &msg) { onMap(msg); });
  plan();
}

void Preview::onMap(const Map &msg) {
  grid_->reset(nullptr);
  if (msg.header.frame_id != frame_ || !msg.binary || msg.id != "OcTree" ||
      msg.data.empty() || !(std::abs(msg.resolution - grid_->getResolution()) < 1e-8)) {
    return publish(Status::FAILED, "Expected binary " + frame_ + " OcTree at 0.10 m");
  }
  std::istringstream bytes(std::string(msg.data.begin(), msg.data.end()));
  auto tree = std::make_shared<octomap::OcTree>(msg.resolution);
  if (!tree->readBinaryData(bytes) || bytes.peek() != EOF || !tree->size()) {
    return publish(Status::FAILED, "Invalid OctoMap tree");
  }
  map_ns_ = rclcpp::Time(msg.header.stamp).nanoseconds();
  grid_->reset(tree);
  refreshPose();
  checkRemaining();
}

void Preview::checkRemaining() {
  if (!fresh()) {
    return publish(Status::IDLE, "Waiting for fresh tracking map and pose");
  }
  if (!active_.trajectory_id) {
    Trajectory empty;
    empty.header.frame_id = frame_;
    empty.header.stamp = node_->now();
    drawMap(empty);
    markers_->publish(draw(empty));
    return;
  }
  const auto now = node_->now();
  if (now >= rclcpp::Time(active_.valid_until)) {
    have_goal_ = false;
    return publish(Status::IDLE, "Trajectory ended, waiting for a new goal");
  }
  if (grid_->getInflateOccupancy(start_)) {
    return publish(Status::FAILED, "Current position blocked or unknown");
  }
  const auto elapsed = now - rclcpp::Time(active_.header.stamp);
  for (const auto &sample : active_.points) {
    if (rclcpp::Duration(sample.time_from_start).seconds() + 0.5 < elapsed.seconds()) {
      continue;
    }
    const auto &p = sample.position;
    if (grid_->getInflateOccupancy(Vec(p.x, p.y, p.z))) {
      return publish(Status::FAILED, "Remaining trajectory blocked or unknown");
    }
  }
  Status status;
  status.header.frame_id = frame_;
  status.header.stamp = now;
  status.state = Status::READY;
  status.trajectory_id = active_.trajectory_id;
  status.message = "Remaining trajectory clear";
  status_->publish(status);
  drawMap(active_);
  markers_->publish(draw(active_));
}

bool Preview::fresh() const {
  const auto now = node_->now().nanoseconds();
  const auto pose_age = now - pose_ns_;
  const auto map_age = now - map_ns_;
  const bool valid = pose_ns_ > 0 && map_ns_ > 0 && pose_age >= 0 && map_age >= 0 &&
                     pose_age <= 250000000 && map_age <= 1500000000;
  if (!valid && pose_ns_ > 0 && map_ns_ > 0) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
      "Stale planning input (ROS time): EKF2 pose age %.1f ms, depth map age %.1f ms",
      pose_age * 1e-6, map_age * 1e-6);
  }
  return valid;
}

void Preview::refreshPose() {
  // Replacing a large OctoMap can take longer than a pose period. The executor
  // cannot run onPose during that callback. Take the latest queued sample now,
  // keeping its original EKF timestamp and all normal validity checks.
  Pose msg;
  rclcpp::MessageInfo info;
  if (poses_ && poses_->take(msg, info)) {
    onPose(msg);
  }
}

void Preview::onPose(const Pose &msg) {
  const auto &p = msg.pose.position;
  const Vec point(p.x, p.y, p.z);
  const auto stamp = rclcpp::Time(msg.header.stamp).nanoseconds();
  if (msg.header.frame_id != frame_ || !point.allFinite() || stamp <= pose_ns_ ||
      stamp > node_->now().nanoseconds()) {
    return;
  }
  start_ = point;
  pose_ns_ = stamp;
}

void Preview::onGoal(const Pose &msg) {
  refreshPose();
  if (!fresh()) {
    return publish(Status::FAILED, "Tracking goal requires a fresh map and pose");
  }
  const auto &p = msg.pose.position;
  goal_ = Vec(p.x, p.y, p.z);
  have_goal_ = msg.header.frame_id == frame_ && goal_.allFinite();
  if (!have_goal_) {
    return publish(Status::FAILED, "Invalid goal frame or position");
  }
  plan();
}

void Preview::plan() {
  if (!grid_->tree() || !have_goal_ || !fresh()) {
    return publish(Status::IDLE, "Waiting for map, start and goal");
  }
  const double distance = (goal_ - start_).norm();
  if (distance < 0.2 || distance > goal_limit_m_ || std::abs(goal_.z() - start_.z()) > 5.0) {
    std::ostringstream reason;
    reason << "Goal distance " << distance << " m, require 0.2 to " << goal_limit_m_
           << " m and |dz| <= 5 m";
    return publish(Status::FAILED, reason.str());
  }
  const auto clearance = grid_->classify(goal_);
  if (clearance == GridMap::Cell::Occupied) {
    return publish(Status::FAILED, "Obstacle inside goal clearance");
  }
  if (clearance == GridMap::Cell::Unknown) {
    return publish(Status::FAILED, "Goal clearance unobserved, select a visible point first");
  }
  const Vec origin = start_;
  if (grid_->getInflateOccupancy(origin)) {
    return publish(Status::FAILED, "Start blocked or unknown after inflation");
  }
  Status busy;
  busy.header.frame_id = frame_;
  busy.header.stamp = node_->now();
  busy.state = Status::PLANNING;
  status_->publish(busy);

  // Cubic with stationary initial boundary. EGO seeds rebound directions
  // with its 3D A* where the initial straight control polygon is blocked.
  const int n = std::max(8, static_cast<int>(std::ceil(distance / 0.3)));
  const double dt = std::max(0.25, 1.35 * distance / (n * max_speed_));
  Eigen::MatrixXd control(3, n + 5);
  for (int i = 0; i < control.cols(); ++i) {
    const double u = std::clamp((i - 2.0) / n, 0.0, 1.0);
    control.col(i) = origin + u * (goal_ - origin);
  }
  optimizer_.setLocalTargetPt(goal_);
  optimizer_.initControlPoints(control, true);
  Trajectory trajectory;
  if (optimizer_.BsplineOptimizeTrajRebound(control, dt) && control.allFinite()) {
    // Upstream optimizes a soft terminal cost. Enforce the selected stop point.
    control.rightCols(3).colwise() = goal_;
    trajectory = sample(control, dt, origin);
  }
  if (trajectory.points.empty()) {
    return publish(Status::FAILED, "No fully validated EGO spline");
  }
  if (!fresh()) {
    return publish(Status::IDLE, "Pose or map expired during planning");
  }
  publish(Status::READY, "EGO rebound passed full spline checks", std::move(trajectory));
}

Preview::Trajectory Preview::sample(const Eigen::MatrixXd &control, double dt, const Vec &origin) {
  // Derivative control hulls bound speed and acceleration everywhere in time.
  for (int i = 1; i < control.cols(); ++i) {
    dt = std::max(dt, (control.col(i) - control.col(i-1)).norm() / max_speed_);
    if (i >= 2) {
      const Vec d2 = control.col(i) - 2 * control.col(i-1) + control.col(i-2);
      dt = std::max(dt, std::sqrt(d2.norm() / max_acc_));
    }
  }
  ego_planner::UniformBspline spline(control, 3, dt);
  auto vel = spline.getDerivative();
  auto acc = vel.getDerivative();
  const double duration = spline.getTimeSum();
  if (!(duration > 0 && duration <= 90)) {
    return Trajectory();
  }
  // At most 2 cm of travel per collision check, including both endpoints.
  const int steps = std::ceil(duration / std::min(0.05, 0.02 / max_speed_));
  Trajectory result;
  result.points.reserve(steps + 1);
  for (int i = 0; i <= steps; ++i) {
    const double t = duration * (static_cast<double>(i) / steps);
    const Vec p = spline.evaluateDeBoorT(t);
    const Vec v = vel.evaluateDeBoorT(t);
    const Vec a = acc.evaluateDeBoorT(t);
    if (grid_->getInflateOccupancy(p) || !v.allFinite() || !a.allFinite() ||
        v.norm() > max_speed_ + 1e-6 || a.norm() > max_acc_ + 1e-6 ||
        (i == 0 && (p - origin).norm() > 1e-6) ||
        (i == steps && (p - goal_).norm() > 1e-6)) {
      return Trajectory();
    }
    drone_interfaces::msg::TrajectoryPoint pt;
    pt.time_from_start = rclcpp::Duration::from_seconds(t);
    pt.position = xyz<geometry_msgs::msg::Point>(p);
    pt.velocity = xyz<geometry_msgs::msg::Vector3>(v);
    pt.acceleration = xyz<geometry_msgs::msg::Vector3>(a);
    pt.yaw = std::atan2(goal_.y() - start_.y(), goal_.x() - start_.x());
    result.points.push_back(pt);
  }
  return result;
}

void Preview::publish(uint8_t state, const std::string &reason, Trajectory trajectory) {
  // A new map can arrive while pose updates are stale. Clear both layers here
  // instead of briefly drawing them at the last pose until the watchdog fires.
  if (state != Status::READY && grid_->tree() && !fresh()) {
    grid_->reset(nullptr);
  }
  const auto now = node_->now();
  trajectory.header.frame_id = frame_;
  trajectory.header.stamp = now;
  trajectory.valid_until = now;
  if (state == Status::READY && !trajectory.points.empty()) {
    trajectory.trajectory_id = ++sequence_;
    trajectory.valid_until = now + rclcpp::Duration(trajectory.points.back().time_from_start);
  }
  Status msg;
  msg.header = trajectory.header;
  msg.state = state;
  msg.message = reason;
  msg.trajectory_id = trajectory.trajectory_id;
  const auto preview_points = trajectory.points.size();
  auto markers = draw(trajectory);
  if (state != Status::READY) {
    trajectory.points.clear();
  }
  output_->publish(trajectory);
  status_->publish(msg);
  markers_->publish(markers);
  drawMap(trajectory);
  RCLCPP_INFO(node_->get_logger(), "%s, preview=%zu, trajectory=%zu",
              reason.c_str(), preview_points, trajectory.points.size());
  active_ = std::move(trajectory);
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<rclcpp::Node>("ego_preview");
    Preview preview(node);
    rclcpp::spin(node);
  } catch (const std::exception &e) {
    RCLCPP_ERROR(rclcpp::get_logger("ego_preview"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
