#pragma once

#include "board.hpp"

#include <Eigen/Geometry>
#include <opencv2/core.hpp>

#include <array>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace spr_calib {

struct CameraModel {
  cv::Matx33d K = cv::Matx33d::eye();
  std::vector<double> distortion;
  cv::Size resolution;
  std::string image_topic;
  std::string frame_id;
};

struct StereoModel {
  std::array<CameraModel, 2> cameras;
  // Maps points from the left camera optical frame to the right optical frame.
  Eigen::Isometry3d T_c1_c0 = Eigen::Isometry3d::Identity();
  BoardConfig board;
};

struct ImuMeasurement {
  int64_t stamp_ns = 0;
  double t = 0.0;  // Seconds from JointData::origin_ns, not floating-point epoch.
  Eigen::Vector3d angular_velocity = Eigen::Vector3d::Zero();  // FLU, rad/s.
  Eigen::Vector3d specific_force = Eigen::Vector3d::Zero();  // FLU, m/s^2.
};

struct BoardObservation {
  int64_t stamp_ns = 0;
  double t = 0.0;
  std::array<std::vector<cv::Point2f>, 2> corners;
  // W is the stationary checkerboard frame. Initial camera pose from stereo PnP.
  Eigen::Quaterniond q_W_C = Eigen::Quaterniond::Identity();
  Eigen::Vector3d p_W_C = Eigen::Vector3d::Zero();
  double reprojection_rms_px = 0.0;
};

struct DataOptions {
  std::filesystem::path bag;
  std::filesystem::path camchain;
  std::string imu_topic = "/spr/imu";
  std::string timesync_topic = "/fmu/out/timesync_status";
  std::string diagnostics_topic = "/spr/diagnostics";
  bool raw_px4 = false;
  double min_frame_interval_s = 0.05;
  double stereo_tolerance_s = 0.001;
  double max_imu_gap_s = 0.1;
  double max_visual_gap_s = 0.25;
  double max_pnp_rms_px = 5.0;  // Input pose gate, not calibration acceptance.
  double time_offset_margin_s = 0.05;  // Validate DDS health across all queried IMU times.
  std::size_t max_frames = 400;
};

struct JointData {
  int64_t origin_ns = 0;
  StereoModel stereo;
  std::vector<ImuMeasurement> imu;
  std::vector<BoardObservation> observations;
  std::string bag_path;
  std::string imu_topic;
  std::string imu_frame = "imu_link";
  bool raw_px4 = false;
  double imu_rate_hz = 0.0;
  std::size_t rejected_images = 0;
  std::vector<std::string> warnings;
};

StereoModel readStereoModel(const std::filesystem::path& path);
JointData readJointData(const DataOptions& options);
ImuMeasurement interpolateImu(const JointData& data, double t);

}  // namespace spr_calib
