#pragma once

#include "joint_data.hpp"

namespace spr_calib {

struct RotationInitialization {
  Eigen::Quaterniond q_I_C = Eigen::Quaterniond::Identity();
  Eigen::Vector3d gyro_bias = Eigen::Vector3d::Zero();
  double time_offset_s = 0.0;  // t_imu = t_cam + time_offset_s.
  double rotation_rms_rad = 0.0;
  double excitation_ratio = 0.0;
};

RotationInitialization initializeRotation(const JointData& data,
                                          double max_time_offset_s = 0.05);

}  // namespace spr_calib
