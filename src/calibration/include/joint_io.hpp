#pragma once

#include "joint_optimizer.hpp"

#include <px4_bridge/conversion.hpp>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <ostream>
#include <stdexcept>

namespace spr_calib {

inline void printRawPx4InputHelp(std::ostream& out) {
  out << "--raw-px4 needs " << px4_bridge::TimeSyncConfig{}.min_samples
      << " consecutive healthy DDS TimesyncStatus messages on\n"
      << DataOptions{}.timesync_topic << " in each bag. Earlier IMU samples and images are discarded.\n"
      << "A short bag may have too little usable motion after sync.\n";
}

inline YAML::Node vectorYaml(const Eigen::Vector3d& value) {
  YAML::Node node(YAML::NodeType::Sequence);
  for (int axis = 0; axis < 3; ++axis) node.push_back(value[axis]);
  node.SetStyle(YAML::EmitterStyle::Flow);
  return node;
}

inline YAML::Node transformYaml(const Eigen::Isometry3d& transform) {
  YAML::Node node(YAML::NodeType::Sequence);
  for (int row = 0; row < 4; ++row) {
    YAML::Node values(YAML::NodeType::Sequence);
    for (int col = 0; col < 4; ++col) values.push_back(transform.matrix()(row, col));
    values.SetStyle(YAML::EmitterStyle::Flow);
    node.push_back(values);
  }
  return node;
}

inline void writeYaml(const std::filesystem::path& path, const YAML::Node& node,
                      bool opencv_header = false) {
  YAML::Emitter emitter;
  emitter.SetDoublePrecision(17);
  emitter << node;
  if (!emitter.good()) throw std::runtime_error("cannot serialize " + path.string());
  std::ofstream file(path);
  if (!file) throw std::runtime_error("cannot open " + path.string());
  if (opencv_header) file << "%YAML:1.0\n---\n";
  file << emitter.c_str() << '\n';
  file.close();
  if (!file) throw std::runtime_error("cannot finish writing " + path.string());
}

inline YAML::Node metricsYaml(const JointMetrics& metrics) {
  YAML::Node node;
  node["reprojection_rms_px"] = metrics.reprojection_rms_px;
  node["gyro_interval_closure_rms_rad_s"] = metrics.gyro_rms_rad_s;
  node["accel_interval_closure_rms_m_s2"] = metrics.accel_rms_m_s2;
  node["position_interval_closure_rms_m"] = metrics.position_rms_m;
  node["intervals"] = metrics.intervals;
  node["meaning"] = "trajectory consistency; not IMU noise or VIO accuracy";
  return node;
}

inline Eigen::Isometry3d cameraToImu(const JointParameters& parameters) {
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.linear() = parameters.q_I_C.normalized().toRotationMatrix();
  transform.translation() = parameters.p_I_C;
  return transform;
}

inline YAML::Node parametersYaml(const JointParameters& parameters) {
  YAML::Node node;
  node["T_imu_cam"] = transformYaml(cameraToImu(parameters));
  node["T_cam_imu"] = transformYaml(cameraToImu(parameters).inverse());
  node["timeshift_cam_imu"] = parameters.time_offset_s;
  node["gyro_bias_rad_s"] = vectorYaml(parameters.gyro_bias);
  node["accel_bias_m_s2"] = vectorYaml(parameters.accel_bias);
  node["gravity_board_m_s2"] = vectorYaml(parameters.gravity_W);
  node["time_convention"] = "t_imu = t_cam + timeshift_cam_imu; DDS mapping already applied";
  node["frame_convention"] = "T_A_B maps B to A; camera optical; IMU FLU; W is fixed board";
  node["translation_unit"] = "m";
  return node;
}

inline Eigen::Vector3d readVector3(const YAML::Node& node, const char* key) {
  const auto values = node[key].as<std::vector<double>>();
  if (values.size() != 3) throw std::runtime_error(std::string(key) + " needs 3 entries");
  Eigen::Vector3d value(values[0], values[1], values[2]);
  if (!value.allFinite()) throw std::runtime_error(std::string(key) + " is nonfinite");
  return value;
}

inline JointParameters readParameters(const YAML::Node& report) {
  const auto node = report["parameters"];
  const auto matrix = node["T_imu_cam"];
  if (!matrix.IsSequence() || matrix.size() != 4) throw std::runtime_error("T_imu_cam must be 4x4");
  Eigen::Matrix4d transform;
  for (int row = 0; row < 4; ++row) {
    if (!matrix[row].IsSequence() || matrix[row].size() != 4) throw std::runtime_error("T_imu_cam must be 4x4");
    for (int col = 0; col < 4; ++col) transform(row, col) = matrix[row][col].as<double>();
  }
  const Eigen::Matrix3d rotation = transform.block<3, 3>(0, 0);
  if (!transform.allFinite() ||
      (transform.row(3) - Eigen::RowVector4d(0, 0, 0, 1)).norm() > 1e-9 ||
      (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).norm() > 1e-6 ||
      std::abs(rotation.determinant() - 1.0) > 1e-6) {
    throw std::runtime_error("T_imu_cam is not a finite rigid transform");
  }
  JointParameters result;
  result.q_I_C = Eigen::Quaterniond(rotation).normalized();
  result.p_I_C = transform.block<3, 1>(0, 3);
  result.time_offset_s = node["timeshift_cam_imu"].as<double>();
  if (!std::isfinite(result.time_offset_s)) throw std::runtime_error("nonfinite time offset");
  result.gyro_bias = readVector3(node, "gyro_bias_rad_s");
  result.accel_bias = readVector3(node, "accel_bias_m_s2");
  result.gravity_W = readVector3(node, "gravity_board_m_s2");
  if (result.gravity_W.norm() < 1.0) throw std::runtime_error("invalid gravity vector");
  return result;
}

inline YAML::Node chainYaml(const StereoModel& stereo, const JointParameters& parameters,
                            bool for_openvins = false) {
  YAML::Node chain;
  chain["status"] = "CANDIDATE";
  chain["board"]["cols"] = stereo.board.cols;
  chain["board"]["rows"] = stereo.board.rows;
  chain["board"]["square_m"] = stereo.board.square_m;
  const Eigen::Isometry3d T_c0_imu = cameraToImu(parameters).inverse();
  for (int camera = 0; camera < 2; ++camera) {
    const auto& model = stereo.cameras[camera];
    auto node = chain["cam" + std::to_string(camera)];
    node["camera_model"] = "pinhole";
    node["distortion_model"] = "radtan";
    for (double value : {model.K(0, 0), model.K(1, 1), model.K(0, 2), model.K(1, 2)}) node["intrinsics"].push_back(value);
    const std::size_t count = for_openvins ? 4 : model.distortion.size();
    if (for_openvins && model.distortion.size() == 5 && std::abs(model.distortion[4]) > 1e-12) {
      throw std::runtime_error("OpenVINS radtan export cannot drop nonzero k3");
    }
    for (std::size_t i = 0; i < count; ++i) node["distortion_coeffs"].push_back(model.distortion.at(i));
    node["resolution"].push_back(model.resolution.width);
    node["resolution"].push_back(model.resolution.height);
    node["rostopic"] = model.image_topic;
    node["frame_id"] = model.frame_id;
    node["cam_overlaps"].push_back(1 - camera);
    const Eigen::Isometry3d T_cam_imu = camera == 0 ? T_c0_imu : stereo.T_c1_c0 * T_c0_imu;
    node["T_cam_imu"] = transformYaml(T_cam_imu);
    node["timeshift_cam_imu"] = parameters.time_offset_s;
    if (camera == 1) node["T_cn_cnm1"] = transformYaml(stereo.T_c1_c0);
  }
  return chain;
}

inline YAML::Node dataYaml(const JointData& data, const DataOptions& options) {
  YAML::Node node;
  node["bag"] = data.bag_path;
  node["camchain"] = std::filesystem::absolute(options.camchain).string();
  node["imu_topic"] = data.imu_topic;
  node["raw_px4"] = data.raw_px4;
  node["imu_frame"] = data.imu_frame;
  node["origin_ns"] = data.origin_ns;
  node["imu_samples"] = data.imu.size();
  node["imu_rate_hz"] = data.imu_rate_hz;
  node["image_pairs"] = data.observations.size();
  node["rejected_images"] = data.rejected_images;
  if (!data.observations.empty()) {
    node["first_image_stamp_ns"] = data.observations.front().stamp_ns;
    node["last_image_stamp_ns"] = data.observations.back().stamp_ns;
  }
  for (const auto& warning : data.warnings) node["warnings"].push_back(warning);
  node["min_frame_interval_s"] = options.min_frame_interval_s;
  node["stereo_tolerance_s"] = options.stereo_tolerance_s;
  node["max_imu_gap_s"] = options.max_imu_gap_s;
  node["max_visual_gap_s"] = options.max_visual_gap_s;
  node["max_pnp_rms_px"] = options.max_pnp_rms_px;
  node["time_offset_margin_s"] = options.time_offset_margin_s;
  return node;
}

}  // namespace spr_calib
