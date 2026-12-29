#pragma once

#include "drone_control/types.hpp"

namespace drone_control {
/// @brief Validate OpenVINS global pose, unit quaternion and covariance diagonals.
bool validPose(const Pose &pose, bool check_attitude = true);
/// @brief CCW yaw in radians about global up for the FLU flight IMU.
double visionYaw(const Pose &pose);
/// @brief Initial XY translation in local vision FRD, metres. Keep fixed for one VIO segment.
Eigen::Vector2d horizontalOffset(const Pose &pose, const Local &local);
/// @brief Both times in host DDS microseconds.
Odometry visualOdometry(const Pose &pose, int64_t sample_us, int64_t publish_us,
                        const Eigen::Vector2d &offset);
}  // namespace drone_control
