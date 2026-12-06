#include "joint_data.hpp"

#include <px4_bridge/conversion.hpp>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/storage_filter.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace spr_calib {
namespace {

constexpr int64_t kDiagnosticFreshnessNs = 2500000000LL;
constexpr int64_t kMaxReceiveAgeNs = 200000000LL;

[[noreturn]] void fail(const std::string& message) {
  throw std::runtime_error("joint data: " + message);
}

int64_t secondsToNs(double seconds, const std::string& name, bool allow_zero = false) {
  if (!std::isfinite(seconds) || seconds < 0.0 || (!allow_zero && seconds == 0.0)) {
    fail(name + " must be finite and " + (allow_zero ? "nonnegative" : "positive"));
  }
  const long double nanoseconds = std::round(static_cast<long double>(seconds) * 1e9L);
  if (nanoseconds > static_cast<long double>(std::numeric_limits<int64_t>::max())) {
    fail(name + " is outside the integer nanosecond range");
  }
  return static_cast<int64_t>(nanoseconds);
}

int64_t beforeMargin(int64_t stamp, int64_t margin_ns) {
  if (stamp <= margin_ns) {
    fail("time-offset health window begins at a nonpositive timestamp");
  }
  return stamp - margin_ns;
}

int64_t afterMargin(int64_t stamp, int64_t margin_ns) {
  if (stamp <= 0 || stamp > std::numeric_limits<int64_t>::max() - margin_ns) {
    fail("time-offset health window exceeds the timestamp range");
  }
  return stamp + margin_ns;
}

int64_t headerStamp(const builtin_interfaces::msg::Time& stamp) {
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000U) {
    fail("invalid ROS header timestamp");
  }
  const int64_t ns = static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
  if (ns <= 0) {
    fail("zero ROS header timestamp");
  }
  return ns;
}

// SerializedBagMessage was renamed in Jazzy. Keep the read-only loader usable
// with both the Humble time_stamp and the Jazzy recv_timestamp member.
template<typename T, typename = void>
struct HasReceiveTimestamp : std::false_type {};
template<typename T>
struct HasReceiveTimestamp<T, std::void_t<decltype(std::declval<T>().recv_timestamp)>>
    : std::true_type {};

template<typename T>
int64_t receiveStamp(const T& record) {
  if constexpr (HasReceiveTimestamp<T>::value) {
    return record.recv_timestamp;
  } else {
    return record.time_stamp;
  }
}

template<typename Message>
Message deserialize(const rosbag2_storage::SerializedBagMessage& record) {
  if (!record.serialized_data || !record.serialized_data->buffer) {
    fail("empty serialized message on " + record.topic_name);
  }
  rclcpp::SerializedMessage serialized(*record.serialized_data);
  rclcpp::Serialization<Message> serializer;
  Message message;
  serializer.deserialize_message(&serialized, &message);
  return message;
}

void checkIncreasing(int64_t stamp, std::optional<int64_t>& previous,
                     const std::string& label) {
  if (previous && stamp <= *previous) {
    fail(label + " timestamps are not strictly increasing; do not sort or merge segments");
  }
  previous = stamp;
}

double finiteScalar(const YAML::Node& node, const std::string& label) {
  if (!node || !node.IsScalar()) {
    fail("missing scalar " + label);
  }
  const double value = node.as<double>();
  if (!std::isfinite(value)) {
    fail(label + " is not finite");
  }
  return value;
}

std::vector<double> finiteArray(const YAML::Node& node, std::size_t size,
                                const std::string& label) {
  if (!node || !node.IsSequence() || node.size() != size) {
    fail(label + " must contain " + std::to_string(size) + " values");
  }
  std::vector<double> result;
  result.reserve(size);
  for (std::size_t i = 0; i < size; ++i) {
    result.push_back(finiteScalar(node[i], label));
  }
  return result;
}

cv::Mat distortionMat(const CameraModel& camera) {
  return cv::Mat(camera.distortion).clone();
}

Eigen::Isometry3d readTransform(const YAML::Node& node) {
  if (!node || !node.IsSequence() || node.size() != 4) {
    fail("cam1.T_cn_cnm1 must be a 4 by 4 matrix (cam0 to cam1, metres)");
  }
  Eigen::Matrix4d matrix;
  for (int row = 0; row < 4; ++row) {
    const auto values = finiteArray(node[row], 4, "cam1.T_cn_cnm1 row");
    for (int col = 0; col < 4; ++col) {
      matrix(row, col) = values[col];
    }
  }
  const Eigen::Matrix3d rotation = matrix.topLeftCorner<3, 3>();
  if ((matrix.row(3) - Eigen::RowVector4d(0.0, 0.0, 0.0, 1.0)).norm() > 1e-8 ||
      (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).norm() > 1e-5 ||
      std::abs(rotation.determinant() - 1.0) > 1e-5) {
    fail("cam1.T_cn_cnm1 is not a rigid homogeneous transform");
  }
  if (matrix.topRightCorner<3, 1>().norm() <= 1e-6) {
    fail("stereo baseline is zero or too small; check units and cam0-to-cam1 transform");
  }
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.matrix() = matrix;
  return transform;
}

cv::Mat grayImage(const sensor_msgs::msg::Image& image, const CameraModel& camera,
                  std::string& observed_frame) {
  if (image.width != static_cast<uint32_t>(camera.resolution.width) ||
      image.height != static_cast<uint32_t>(camera.resolution.height)) {
    fail("image dimensions do not match camchain.yaml on " + camera.image_topic);
  }
  if (image.header.frame_id.empty()) {
    fail("empty image optical frame on " + camera.image_topic);
  }
  if (!camera.frame_id.empty() && image.header.frame_id != camera.frame_id) {
    fail("image frame differs from camchain.yaml on " + camera.image_topic);
  }
  if (!observed_frame.empty() && observed_frame != image.header.frame_id) {
    fail("image frame changes within " + camera.image_topic);
  }
  observed_frame = image.header.frame_id;
  const bool mono = image.encoding == "mono8";
  const bool rgb = image.encoding == "rgb8";
  const bool bgr = image.encoding == "bgr8";
  if (!mono && !rgb && !bgr) {
    fail("unsupported image encoding " + image.encoding + "; use mono8, rgb8 or bgr8");
  }
  const uint64_t row_bytes = static_cast<uint64_t>(image.width) * (mono ? 1U : 3U);
  const uint64_t payload_bytes = static_cast<uint64_t>(image.step) * image.height;
  if (image.step < row_bytes || payload_bytes != image.data.size()) {
    fail("invalid image step or payload length on " + camera.image_topic);
  }
  const cv::Mat view(static_cast<int>(image.height), static_cast<int>(image.width),
                     mono ? CV_8UC1 : CV_8UC3, const_cast<uint8_t*>(image.data.data()), image.step);
  if (mono) {
    return view.clone();
  }
  cv::Mat gray;
  cv::cvtColor(view, gray, rgb ? cv::COLOR_RGB2GRAY : cv::COLOR_BGR2GRAY);
  return gray;
}

struct PendingImage {
  int64_t stamp_ns = 0;
  cv::Mat gray;
};

struct PoseCandidate {
  BoardObservation observation;
  double error = std::numeric_limits<double>::infinity();
};

std::optional<BoardObservation> observeBoard(
    const std::array<PendingImage, 2>& images, const StereoModel& model,
    const BoardObservation* previous, double max_pnp_rms_px) {
  std::array<std::vector<cv::Point2f>, 2> detected;
  for (std::size_t camera = 0; camera < 2; ++camera) {
    if (!detectCorners(images[camera].gray, model.board.cols, model.board.rows,
                       detected[camera])) {
      return std::nullopt;
    }
  }
  const auto object_points = makeObjectPoints(model.board.cols, model.board.rows,
                                              model.board.square_m);
  const cv::Mat K0(model.cameras[0].K);
  const cv::Mat K1(model.cameras[1].K);
  const cv::Mat D0 = distortionMat(model.cameras[0]);
  const cv::Mat D1 = distortionMat(model.cameras[1]);
  std::vector<PoseCandidate> candidates;
  // An unmarked checkerboard may be detected in either 180-degree order.
  // Stereo projection chooses the right ordering; temporal continuity chooses
  // the fixed board frame without pretending that a large jump is real motion.
  for (int reverse_left = 0; reverse_left < 2; ++reverse_left) {
    auto left = detected[0];
    if (reverse_left) {
      std::reverse(left.begin(), left.end());
    }
    std::vector<cv::Mat> rvecs;
    std::vector<cv::Mat> tvecs;
    if (!cv::solvePnPGeneric(object_points, left, K0, D0, rvecs, tvecs, false,
                             cv::SOLVEPNP_IPPE)) {
      continue;
    }
    for (std::size_t solution = 0; solution < rvecs.size(); ++solution) {
      cv::Mat rotation_cv;
      cv::Rodrigues(rvecs[solution], rotation_cv);
      Eigen::Isometry3d T_C_W = Eigen::Isometry3d::Identity();
      for (int row = 0; row < 3; ++row) {
        T_C_W.translation()[row] = tvecs[solution].at<double>(row);
        for (int col = 0; col < 3; ++col) {
          T_C_W.linear()(row, col) = rotation_cv.at<double>(row, col);
        }
      }
      const Eigen::Isometry3d T_C1_W = model.T_c1_c0 * T_C_W;
      bool positive_depth = T_C_W.matrix().allFinite() && T_C1_W.matrix().allFinite();
      for (const auto& point : object_points) {
        const Eigen::Vector3d p(point.x, point.y, point.z);
        positive_depth = positive_depth && (T_C_W * p).z() > 1e-5 &&
                          (T_C1_W * p).z() > 1e-5;
      }
      if (!positive_depth) {
        continue;
      }
      cv::Matx33d right_rotation;
      cv::Vec3d right_translation;
      for (int row = 0; row < 3; ++row) {
        right_translation[row] = T_C1_W.translation()[row];
        for (int col = 0; col < 3; ++col) {
          right_rotation(row, col) = T_C1_W.linear()(row, col);
        }
      }
      cv::Vec3d right_rvec;
      cv::Rodrigues(right_rotation, right_rvec);
      std::vector<cv::Point2f> projected_left;
      std::vector<cv::Point2f> projected_right;
      cv::projectPoints(object_points, rvecs[solution], tvecs[solution], K0, D0,
                         projected_left);
      cv::projectPoints(object_points, right_rvec, right_translation, K1, D1,
                         projected_right);
      for (int reverse_right = 0; reverse_right < 2; ++reverse_right) {
        auto right = detected[1];
        if (reverse_right) {
          std::reverse(right.begin(), right.end());
        }
        double error_sq = 0.0;
        for (std::size_t point = 0; point < object_points.size(); ++point) {
          const auto e0 = projected_left[point] - left[point];
          const auto e1 = projected_right[point] - right[point];
          error_sq += e0.dot(e0) + e1.dot(e1);
        }
        const double rms = std::sqrt(error_sq / (2.0 * object_points.size()));
        if (!std::isfinite(rms) || rms > max_pnp_rms_px) {
          continue;
        }
        PoseCandidate candidate;
        candidate.error = rms;
        candidate.observation.stamp_ns = images[0].stamp_ns;
        candidate.observation.corners = {left, right};
        const auto T_W_C = T_C_W.inverse();
        candidate.observation.q_W_C = Eigen::Quaterniond(T_W_C.linear()).normalized();
        candidate.observation.p_W_C = T_W_C.translation();
        candidate.observation.reprojection_rms_px = rms;
        candidates.push_back(std::move(candidate));
      }
    }
  }
  if (candidates.empty()) {
    return std::nullopt;
  }
  const double best_error = std::min_element(candidates.begin(), candidates.end(),
      [](const auto& a, const auto& b) { return a.error < b.error; })->error;
  std::size_t best = 0;
  double best_score = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < candidates.size(); ++i) {
    if (candidates[i].error > best_error + 0.1) {
      continue;
    }
    const auto& observation = candidates[i].observation;
    const double score = previous
        ? previous->q_W_C.angularDistance(observation.q_W_C) +
          (previous->p_W_C - observation.p_W_C).norm()
        : candidates[i].error;
    if (score < best_score) {
      best = i;
      best_score = score;
    }
  }
  return candidates[best].observation;
}

struct BridgeDiagnostic {
  int64_t stamp_ns = 0;
  uint64_t segment = 0;
  bool healthy = false;
  bool rate_warning = false;
};

std::optional<BridgeDiagnostic> readDiagnostic(
    const diagnostic_msgs::msg::DiagnosticArray& message, int64_t receive_ns) {
  for (const auto& status : message.status) {
    if (status.name != "px4_bridge/imu") {
      continue;
    }
    BridgeDiagnostic result;
    result.stamp_ns = headerStamp(message.header.stamp);
    if (std::abs(static_cast<long double>(result.stamp_ns) - receive_ns) > kMaxReceiveAgeNs) {
      fail("px4_bridge diagnostic is outside the recorded host time domain or stale");
    }
    std::map<std::string, std::string> values;
    for (const auto& item : status.values) {
      values[item.key] = item.value;
    }
    const auto segment = values.find("segment_id");
    if (segment == values.end() || segment->second.empty() || segment->second[0] == '-') {
      fail("px4_bridge diagnostic has no valid segment_id");
    }
    std::size_t consumed = 0;
    try {
      result.segment = std::stoull(segment->second, &consumed);
    } catch (const std::exception&) {
      fail("invalid px4_bridge diagnostic segment_id");
    }
    if (consumed != segment->second.size()) {
      fail("invalid px4_bridge diagnostic segment_id");
    }
    result.rate_warning = status.level == diagnostic_msgs::msg::DiagnosticStatus::WARN &&
                          status.message == "imu_rate_below_target";
    const bool sync_ready = values["sync_ready"] == "True" || values["sync_ready"] == "true";
    result.healthy = (status.level == diagnostic_msgs::msg::DiagnosticStatus::OK ||
                      result.rate_warning) && sync_ready &&
                     values["sync_protocol"] == "uxrce_dds_timesync_status" &&
                     values["timestamp_mode"] == "agent_synced_no_second_offset" &&
                     values["frame_id"] == "imu_link" &&
                     values["frame_conversion"] == "FRD_to_FLU_diag_1_minus1_minus1";
    return result;
  }
  return std::nullopt;
}

void validateDiagnostics(JointData& data, const std::vector<BridgeDiagnostic>& diagnostics,
                         bool topic_present, int64_t margin_ns) {
  // Reject an invalid integer query window even when diagnostics were omitted.
  beforeMargin(data.observations.front().stamp_ns, margin_ns);
  afterMargin(data.observations.back().stamp_ns, margin_ns);
  if (diagnostics.empty()) {
    if (topic_present) {
      fail("diagnostic topic exists but contains no px4_bridge/imu status");
    }
    data.warnings.push_back("No px4_bridge/imu diagnostics recorded; bridge segment continuity "
                            "cannot be independently verified.");
    return;
  }
  const auto first_healthy = std::find_if(diagnostics.begin(), diagnostics.end(),
                                         [](const auto& item) { return item.healthy; });
  if (first_healthy == diagnostics.end()) {
    fail("no healthy uXRCE-DDS bridge diagnostic was recorded");
  }
  const int64_t earliest_image_ns = afterMargin(first_healthy->stamp_ns, margin_ns);
  const auto keep = std::lower_bound(data.observations.begin(), data.observations.end(),
      earliest_image_ns, [](const auto& item, int64_t stamp) { return item.stamp_ns < stamp; });
  if (keep != data.observations.begin()) {
    data.warnings.push_back("Discarded leading images without a healthy bridge diagnostic "
                            "over the complete time-offset search margin.");
    data.observations.erase(data.observations.begin(), keep);
  }
  if (data.observations.empty()) {
    fail("no visual observations after healthy DDS bridge diagnostics");
  }
  const int64_t first_ns = beforeMargin(data.observations.front().stamp_ns, margin_ns);
  const int64_t last_ns = afterMargin(data.observations.back().stamp_ns, margin_ns);
  auto start = std::upper_bound(diagnostics.begin(), diagnostics.end(), first_ns,
      [](int64_t stamp, const auto& item) { return stamp < item.stamp_ns; });
  if (start == diagnostics.begin()) {
    fail("missing bridge diagnostic at the first visual observation");
  }
  --start;
  if (!start->healthy || first_ns - start->stamp_ns > kDiagnosticFreshnessNs) {
    fail("bridge diagnostic is unhealthy or stale at the first visual observation");
  }
  const uint64_t segment = start->segment;
  int64_t previous_stamp = start->stamp_ns;
  bool rate_warning = false;
  for (auto it = start; it != diagnostics.end() && it->stamp_ns <= last_ns; ++it) {
    if (!it->healthy || it->segment != segment ||
        it->stamp_ns - previous_stamp > kDiagnosticFreshnessNs) {
      fail("visual interval crosses an unhealthy, disconnected or stale bridge segment");
    }
    rate_warning = rate_warning || it->rate_warning;
    previous_stamp = it->stamp_ns;
  }
  if (last_ns - previous_stamp > kDiagnosticFreshnessNs) {
    fail("missing fresh bridge diagnostics at the end of the visual interval");
  }
  if (rate_warning) {
    data.warnings.push_back("Bridge reported imu_rate_below_target; inspect measured IMU rate "
                            "and excitation before accepting calibration.");
  }
}

}  // namespace

StereoModel readStereoModel(const std::filesystem::path& path) {
  const YAML::Node root = YAML::LoadFile(path.string());
  StereoModel model;
  for (std::size_t index = 0; index < model.cameras.size(); ++index) {
    const std::string key = "cam" + std::to_string(index);
    const auto node = root[key];
    if (!node || !node.IsMap()) {
      fail("missing " + key + " in camchain.yaml");
    }
    if (node["camera_model"] && node["camera_model"].as<std::string>() != "pinhole") {
      fail("only the pinhole camera model is supported");
    }
    if (node["distortion_model"]) {
      const auto distortion_model = node["distortion_model"].as<std::string>();
      if (distortion_model != "radtan" && distortion_model != "plumb_bob") {
        fail("only radtan/plumb_bob distortion is supported");
      }
    }
    const auto intrinsics = finiteArray(node["intrinsics"], 4, key + ".intrinsics");
    if (intrinsics[0] <= 0.0 || intrinsics[1] <= 0.0) {
      fail("camera focal lengths must be positive");
    }
    auto& camera = model.cameras[index];
    camera.K = cv::Matx33d(intrinsics[0], 0.0, intrinsics[2],
                          0.0, intrinsics[1], intrinsics[3], 0.0, 0.0, 1.0);
    const auto distortion = node["distortion_coeffs"];
    if (!distortion || !distortion.IsSequence() ||
        (distortion.size() != 4 && distortion.size() != 5)) {
      fail(key + ".distortion_coeffs must contain four or five radtan coefficients");
    }
    camera.distortion = finiteArray(distortion, distortion.size(), key + ".distortion_coeffs");
    const auto resolution = finiteArray(node["resolution"], 2, key + ".resolution");
    for (double dimension : resolution) {
      if (dimension <= 0.0 || dimension > std::numeric_limits<int>::max() ||
          dimension != std::floor(dimension)) {
        fail("camera resolution must contain positive integer dimensions");
      }
    }
    camera.resolution = cv::Size(static_cast<int>(resolution[0]), static_cast<int>(resolution[1]));
    if (!node["rostopic"] || !node["rostopic"].IsScalar()) {
      fail("missing " + key + ".rostopic");
    }
    camera.image_topic = node["rostopic"].as<std::string>();
    if (camera.image_topic.empty() || camera.image_topic.front() != '/') {
      fail("camera image topics must be nonempty absolute ROS topic names");
    }
    if (node["frame_id"]) {
      camera.frame_id = node["frame_id"].as<std::string>();
    }
  }
  if (model.cameras[0].image_topic == model.cameras[1].image_topic) {
    fail("left and right image topics must differ");
  }
  model.T_c1_c0 = readTransform(root["cam1"]["T_cn_cnm1"]);
  if (const auto board = root["board"]) {
    if (board["cols"]) {
      model.board.cols = board["cols"].as<int>();
    }
    if (board["rows"]) {
      model.board.rows = board["rows"].as<int>();
    }
    if (board["square_m"]) {
      model.board.square_m = finiteScalar(board["square_m"], "board.square_m");
    }
    if (board["auto_orientation"]) {
      model.board.auto_orientation = board["auto_orientation"].as<bool>();
    }
  }
  if (model.board.cols < 3 || model.board.rows < 3 || model.board.cols > 100 ||
      model.board.rows > 100 || !std::isfinite(model.board.square_m) || model.board.square_m <= 0.0) {
    fail("invalid board geometry: require 3..100 inner corners per dimension and positive square_m");
  }
  return model;
}

JointData readJointData(const DataOptions& options) {
  const int64_t frame_interval_ns = secondsToNs(options.min_frame_interval_s,
                                                "min_frame_interval_s", true);
  const int64_t stereo_tolerance_ns = secondsToNs(options.stereo_tolerance_s,
                                                  "stereo_tolerance_s", true);
  const int64_t max_imu_gap_ns = secondsToNs(options.max_imu_gap_s, "max_imu_gap_s");
  const int64_t max_visual_gap_ns = secondsToNs(options.max_visual_gap_s, "max_visual_gap_s");
  const int64_t time_margin_ns = secondsToNs(options.time_offset_margin_s,
                                            "time_offset_margin_s", true);
  if (options.max_frames < 3 || frame_interval_ns > max_visual_gap_ns) {
    fail("max_frames must be at least three and min_frame_interval_s must not exceed max_visual_gap_s");
  }
  if (!std::isfinite(options.max_pnp_rms_px) || options.max_pnp_rms_px <= 0.0) {
    fail("max_pnp_rms_px must be finite and positive");
  }
  JointData data;
  data.warnings.push_back("Recorded-time consistency checks enforce IMU/diagnostic receive-age "
                          "within 0.2 s and image receive-age within 2.5 s; these budgets are "
                          "sanity checks, not measured synchronization accuracy.");
  data.stereo = readStereoModel(options.camchain);
  data.bag_path = std::filesystem::weakly_canonical(std::filesystem::absolute(options.bag)).string();
  data.raw_px4 = options.raw_px4;
  data.imu_topic = options.imu_topic;
  if (options.raw_px4 && data.imu_topic == "/spr/imu") {
    data.imu_topic = "/fmu/out/sensor_combined";
  }
  if (data.imu_topic.empty() || data.imu_topic.front() != '/') {
    fail("IMU topic must be an absolute ROS topic name");
  }
  rosbag2_cpp::Reader reader;
  rosbag2_storage::StorageOptions storage;
  storage.uri = options.bag.string();
  reader.open(storage, rosbag2_cpp::ConverterOptions{"cdr", "cdr"});
  std::map<std::string, std::string> types;
  std::map<std::string, std::string> serialization_formats;
  for (const auto& topic : reader.get_all_topics_and_types()) {
    types[topic.name] = topic.type;
    serialization_formats[topic.name] = topic.serialization_format;
  }
  auto require_topic = [&types, &serialization_formats](const std::string& topic,
                                                       const std::string& type) {
    const auto found = types.find(topic);
    if (found == types.end() || found->second != type) {
      fail("required topic " + topic + " must have type " + type);
    }
    if (serialization_formats[topic] != "cdr") {
      fail("unsupported bag serialization format on " + topic);
    }
  };
  for (const auto& camera : data.stereo.cameras) {
    require_topic(camera.image_topic, "sensor_msgs/msg/Image");
  }
  require_topic(data.imu_topic, options.raw_px4 ? "px4_msgs/msg/SensorCombined" : "sensor_msgs/msg/Imu");
  if (options.raw_px4) {
    require_topic(options.timesync_topic, "px4_msgs/msg/TimesyncStatus");
    data.warnings.push_back("Raw PX4 input: revalidate 20 DDS TimesyncStatus samples before "
                            "accepting IMU; initial unsynchronized data and images are discarded. "
                            "Recorded receive time substitutes for an unavailable monotonic clock; "
                            "offline checks cannot prove hardware synchronization accuracy.");
  }
  const bool diagnostics_present = !options.diagnostics_topic.empty() &&
                                    types.count(options.diagnostics_topic) != 0;
  if (diagnostics_present) {
    require_topic(options.diagnostics_topic, "diagnostic_msgs/msg/DiagnosticArray");
  }
  rosbag2_storage::StorageFilter filter;
  filter.topics = {data.imu_topic, data.stereo.cameras[0].image_topic,
                   data.stereo.cameras[1].image_topic};
  if (options.raw_px4) {
    filter.topics.push_back(options.timesync_topic);
  }
  if (diagnostics_present) {
    filter.topics.push_back(options.diagnostics_topic);
  }
  reader.set_filter(filter);

  std::array<std::deque<PendingImage>, 2> pending;
  std::array<std::optional<int64_t>, 2> last_image_stamp;
  std::array<std::string, 2> image_frames;
  std::optional<int64_t> last_imu_stamp;
  std::optional<int64_t> last_record_stamp;
  std::optional<int64_t> last_diagnostic_stamp;
  std::optional<int64_t> last_raw_stamp;
  std::optional<int64_t> last_attempt_stamp;
  std::vector<BridgeDiagnostic> diagnostics;
  std::vector<uint64_t> imu_segments;
  px4_bridge::TimeSyncGate sync;
  px4_bridge::ImuAssembler assembler(0.02, options.max_imu_gap_s);
  uint64_t assembler_segment = sync.state().segment;
  std::size_t raw_warmup_drops = 0;

  auto append_imu = [&](ImuMeasurement sample, uint64_t segment) {
    if (sample.stamp_ns <= 0 || !sample.angular_velocity.allFinite() ||
        !sample.specific_force.allFinite()) {
      fail("IMU has a nonpositive timestamp or nonfinite measurement");
    }
    checkIncreasing(sample.stamp_ns, last_imu_stamp, "IMU");
    if (!data.imu.empty() && sample.stamp_ns - data.imu.back().stamp_ns > max_imu_gap_ns) {
      fail("IMU gap exceeds max_imu_gap_s; select a continuous healthy recording");
    }
    data.imu.push_back(std::move(sample));
    imu_segments.push_back(segment);
  };

  auto consume_pairs = [&]() {
    while (!pending[0].empty() && !pending[1].empty()) {
      const int64_t left_ns = pending[0].front().stamp_ns;
      const int64_t right_ns = pending[1].front().stamp_ns;
      if (std::abs(left_ns - right_ns) > stereo_tolerance_ns) {
        pending[left_ns < right_ns ? 0 : 1].pop_front();
        ++data.rejected_images;
        continue;
      }
      std::array<PendingImage, 2> images{std::move(pending[0].front()),
                                       std::move(pending[1].front())};
      pending[0].pop_front();
      pending[1].pop_front();
      if (data.imu.empty() || (options.raw_px4 && !sync.state().ready) ||
          data.observations.size() >= options.max_frames ||
          (last_attempt_stamp && left_ns - *last_attempt_stamp < frame_interval_ns)) {
        continue;
      }
      last_attempt_stamp = left_ns;
      const auto observation = observeBoard(images, data.stereo,
          data.observations.empty() ? nullptr : &data.observations.back(), options.max_pnp_rms_px);
      if (!observation) {
        ++data.rejected_images;
        continue;
      }
      data.observations.push_back(*observation);
    }
  };

  while (reader.has_next()) {
    const auto record = reader.read_next();
    const int64_t receive_ns = receiveStamp(*record);
    if (receive_ns <= 0 || (last_record_stamp && receive_ns < *last_record_stamp)) {
      fail("bag receive timestamps are nonpositive or nonmonotonic");
    }
    last_record_stamp = receive_ns;
    if (options.raw_px4 && record->topic_name == options.timesync_topic) {
      const auto status = deserialize<px4_msgs::msg::TimesyncStatus>(*record);
      sync.observe(status, receive_ns, receive_ns);
      if (sync.state().segment != assembler_segment) {
        assembler.reset();
        assembler_segment = sync.state().segment;
      }
      continue;
    }
    if (diagnostics_present && record->topic_name == options.diagnostics_topic) {
      const auto diagnostic = readDiagnostic(
          deserialize<diagnostic_msgs::msg::DiagnosticArray>(*record), receive_ns);
      if (diagnostic) {
        checkIncreasing(diagnostic->stamp_ns, last_diagnostic_stamp, "bridge diagnostic");
        diagnostics.push_back(*diagnostic);
      }
      continue;
    }
    if (record->topic_name == data.imu_topic) {
      if (options.raw_px4) {
        const auto message = deserialize<px4_msgs::msg::SensorCombined>(*record);
        const int64_t stamp_ns = px4_bridge::ImuAssembler::gyroMidpointNs(message);
        checkIncreasing(stamp_ns, last_raw_stamp, "raw PX4 gyro");
        try {
          sync.validateSample(stamp_ns, receive_ns, receive_ns);
        } catch (const px4_bridge::SampleRejected&) {
          ++raw_warmup_drops;
          assembler.reset();
          assembler_segment = sync.state().segment;
          continue;
        }
        if (sync.state().segment != assembler_segment) {
          assembler.reset();
          assembler_segment = sync.state().segment;
        }
        try {
          for (const auto& sample : assembler.add(message)) {
            ImuMeasurement converted;
            converted.stamp_ns = sample.timestamp_ns;
            for (int axis = 0; axis < 3; ++axis) {
              converted.angular_velocity[axis] = sample.angular_velocity[axis];
              converted.specific_force[axis] = sample.linear_acceleration[axis];
            }
            append_imu(converted, assembler_segment);
          }
        } catch (const px4_bridge::SampleRejected& error) {
          fail(std::string("raw PX4 IMU rejected: ") + error.what());
        }
      } else {
        const auto message = deserialize<sensor_msgs::msg::Imu>(*record);
        if (message.header.frame_id != "imu_link") {
          fail("/spr/imu must use the FLU imu_link frame; do not apply FRD-to-FLU twice");
        }
        if (message.angular_velocity_covariance[0] == -1.0 ||
            message.linear_acceleration_covariance[0] == -1.0) {
          fail("IMU message marks angular velocity or specific force as unavailable");
        }
        ImuMeasurement sample;
        sample.stamp_ns = headerStamp(message.header.stamp);
        if (std::abs(static_cast<long double>(sample.stamp_ns) - receive_ns) > kMaxReceiveAgeNs) {
          fail("/spr/imu timestamp is outside the recorded host time domain or stale");
        }
        sample.angular_velocity = Eigen::Vector3d(message.angular_velocity.x,
            message.angular_velocity.y, message.angular_velocity.z);
        sample.specific_force = Eigen::Vector3d(message.linear_acceleration.x,
            message.linear_acceleration.y, message.linear_acceleration.z);
        // sensor_msgs/Imu orientation is deliberately unused. Bridge output is
        // already in agent time and FLU; no DDS offset or axis transform here.
        append_imu(sample, 0);
      }
      continue;
    }
    for (std::size_t camera = 0; camera < 2; ++camera) {
      if (record->topic_name != data.stereo.cameras[camera].image_topic) {
        continue;
      }
      const auto image = deserialize<sensor_msgs::msg::Image>(*record);
      const int64_t stamp_ns = headerStamp(image.header.stamp);
      if (std::abs(static_cast<long double>(stamp_ns) - receive_ns) > kDiagnosticFreshnessNs) {
        fail("camera timestamp is outside the recorded host time domain or more than 2.5 s stale");
      }
      checkIncreasing(stamp_ns, last_image_stamp[camera], "camera " + std::to_string(camera));
      pending[camera].push_back({stamp_ns,
          grayImage(image, data.stereo.cameras[camera], image_frames[camera])});
      consume_pairs();
      // Bound image memory when a stream is missing or delayed. Header order is
      // never repaired by sorting; unmatched images are explicitly rejected.
      if (pending[camera].size() > 32) {
        pending[camera].pop_front();
        ++data.rejected_images;
      }
      break;
    }
  }
  data.rejected_images += pending[0].size() + pending[1].size();
  if (data.imu.size() < 2 || data.observations.empty()) {
    fail("bag has insufficient valid IMU or stereo checkerboard observations");
  }
  if (options.raw_px4) {
    data.warnings.push_back("Raw DDS gate discarded " + std::to_string(raw_warmup_drops) +
                            " sensor messages while synchronization was unavailable; trailing "
                            "unbracketed accelerometer interpolation was not extrapolated.");
  }
  const auto first = std::lower_bound(data.observations.begin(), data.observations.end(),
      data.imu.front().stamp_ns, [](const auto& item, int64_t stamp) { return item.stamp_ns < stamp; });
  const auto last = std::upper_bound(data.observations.begin(), data.observations.end(),
      data.imu.back().stamp_ns, [](int64_t stamp, const auto& item) { return stamp < item.stamp_ns; });
  const std::size_t retained = static_cast<std::size_t>(std::distance(first, last));
  if (retained != data.observations.size()) {
    data.warnings.push_back("Discarded visual observations outside the recorded IMU interval.");
    std::vector<BoardObservation> overlapping(first, last);
    data.observations = std::move(overlapping);
  }
  if (data.observations.empty()) {
    fail("image and IMU timestamps have no overlap; check time domains");
  }
  validateDiagnostics(data, diagnostics, diagnostics_present, time_margin_ns);
  if (data.observations.size() < 3) {
    fail("fewer than three usable stereo observations in the healthy common time interval");
  }
  for (std::size_t i = 1; i < data.observations.size(); ++i) {
    if (data.observations[i].stamp_ns - data.observations[i - 1].stamp_ns > max_visual_gap_ns) {
      fail("checkerboard observation gap exceeds max_visual_gap_s; record continuously visible "
           "motion or explicitly choose a justified visual gap limit");
    }
  }
  if (options.raw_px4) {
    const int64_t support_start_ns = beforeMargin(data.observations.front().stamp_ns, time_margin_ns);
    const int64_t support_end_ns = afterMargin(data.observations.back().stamp_ns, time_margin_ns);
    const auto begin = std::lower_bound(data.imu.begin(), data.imu.end(),
        support_start_ns,
        [](const auto& sample, int64_t stamp) { return sample.stamp_ns < stamp; });
    auto end = std::lower_bound(data.imu.begin(), data.imu.end(),
        support_end_ns,
        [](const auto& sample, int64_t stamp) { return sample.stamp_ns < stamp; });
    if (end != data.imu.end()) {
      ++end;
    }
    std::size_t first_index = static_cast<std::size_t>(std::distance(data.imu.begin(), begin));
    if (first_index > 0) {
      --first_index;
    }
    const std::size_t end_index = static_cast<std::size_t>(std::distance(data.imu.begin(), end));
    for (std::size_t index = first_index; index < end_index; ++index) {
      if (imu_segments[index] != imu_segments[first_index]) {
        fail("selected visual interval crosses a DDS synchronization segment change");
      }
    }
  }
  data.origin_ns = std::min(data.imu.front().stamp_ns, data.observations.front().stamp_ns);
  for (auto& sample : data.imu) {
    sample.t = static_cast<double>(sample.stamp_ns - data.origin_ns) * 1e-9;
  }
  for (auto& observation : data.observations) {
    observation.t = static_cast<double>(observation.stamp_ns - data.origin_ns) * 1e-9;
  }
  data.imu_rate_hz = static_cast<double>(data.imu.size() - 1) /
                     (data.imu.back().t - data.imu.front().t);
  data.stereo.cameras[0].frame_id = image_frames[0];
  data.stereo.cameras[1].frame_id = image_frames[1];
  return data;
}

ImuMeasurement interpolateImu(const JointData& data, double t) {
  if (!std::isfinite(t) || data.imu.empty() || t < data.imu.front().t || t > data.imu.back().t) {
    fail("IMU interpolation requested outside recorded support; extrapolation is forbidden");
  }
  const auto right = std::lower_bound(data.imu.begin(), data.imu.end(), t,
      [](const ImuMeasurement& sample, double target) { return sample.t < target; });
  if (right == data.imu.end()) {
    fail("IMU interpolation has no right bracket");
  }
  if (right->t == t || right == data.imu.begin()) {
    return *right;
  }
  const auto& left = *(right - 1);
  const double span = right->t - left.t;
  if (!(span > 0.0)) {
    fail("IMU interpolation encountered nonmonotonic timestamps");
  }
  const double fraction = (t - left.t) / span;
  ImuMeasurement result;
  result.t = t;
  result.stamp_ns = left.stamp_ns + static_cast<int64_t>(
      std::llround(fraction * static_cast<double>(right->stamp_ns - left.stamp_ns)));
  result.angular_velocity = left.angular_velocity +
      fraction * (right->angular_velocity - left.angular_velocity);
  result.specific_force = left.specific_force +
      fraction * (right->specific_force - left.specific_force);
  return result;
}

}  // namespace spr_calib
