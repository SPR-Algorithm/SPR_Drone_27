#pragma once

#include "rotation_init.hpp"

#include <Eigen/Core>
#include <string>

namespace spr_calib {

struct JointOptions {
  double max_time_offset_s = 0.05;
  int max_iterations = 60;
  double max_integration_step_s = 0.005;
  // Residual scaling for numerical fitting, NOT a measured IMU noise model.
  double pixel_scale_px = 1.0;
  double rotation_scale_rad = 0.01;
  double velocity_scale_m_s = 0.1;
  double position_scale_m = 0.01;
  bool verbose = false;
};

struct JointParameters {
  // Maps camera optical coordinates to the FLU IMU frame.
  Eigen::Quaterniond q_I_C = Eigen::Quaterniond::Identity();
  Eigen::Vector3d p_I_C = Eigen::Vector3d::Zero();
  double time_offset_s = 0.0;  // t_imu = t_cam + time_offset_s, after DDS mapping.
  Eigen::Vector3d gyro_bias = Eigen::Vector3d::Zero();
  Eigen::Vector3d accel_bias = Eigen::Vector3d::Zero();
  Eigen::Vector3d gravity_W = Eigen::Vector3d(0.0, 0.0, -9.80665);
};

struct JointMetrics {
  double reprojection_rms_px = 0.0;
  double gyro_rms_rad_s = 0.0;
  double accel_rms_m_s2 = 0.0;
  double position_rms_m = 0.0;
  std::size_t intervals = 0;
};

struct JointResult {
  JointParameters parameters;
  JointMetrics metrics;
  RotationInitialization initialization;
  bool usable = false;
  bool observable = false;
  double initial_cost = 0.0;
  double final_cost = 0.0;
  int iterations = 0;
  // Local [rotation tangent(rad), translation(m), offset(s)] covariance.
  Eigen::Matrix<double, 7, 7> covariance = Eigen::Matrix<double, 7, 7>::Zero();
  std::string message;
};

JointResult optimizeJoint(const JointData& data, const JointOptions& options);
JointMetrics evaluateJoint(const JointData& data, const JointParameters& parameters,
                           double max_integration_step_s = 0.005);

}  // namespace spr_calib
