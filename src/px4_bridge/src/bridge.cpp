#include "bridge.hpp"

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iterator>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace px4_bridge {
namespace {

using DiagnosticStatus = diagnostic_msgs::msg::DiagnosticStatus;

constexpr const char *kFixedParameters[] = {
  "sensor_topic", "timesync_topic", "imu_topic", "diagnostics_topic",
  "imu_frame_id", "input_time_domain", "timestamp_source", "sync_min_samples",
  "sync_timeout_s", "sync_max_holdover_s", "sync_max_offset_step_us",
  "max_clock_step_s", "max_transport_age_s", "max_gap_s",
  "interpolation_max_gap_s", "min_rate_hz", "gyro_variance", "accel_variance",
  "use_sim_time"};

BridgeConfig readConfig(rclcpp::Node &node) {
  BridgeConfig cfg;
  cfg.sensor_topic = node.declare_parameter<std::string>(
      "sensor_topic", "/fmu/out/sensor_combined");
  cfg.timesync_topic = node.declare_parameter<std::string>(
      "timesync_topic", "/fmu/out/timesync_status");
  cfg.imu_topic = node.declare_parameter<std::string>("imu_topic", "/spr/imu");
  cfg.diagnostics_topic = node.declare_parameter<std::string>(
      "diagnostics_topic", "/spr/diagnostics");
  cfg.imu_frame_id = node.declare_parameter<std::string>("imu_frame_id", "imu_link");
  const auto time_domain = node.declare_parameter<std::string>(
      "input_time_domain", "agent_synced");
  const auto timestamp_source = node.declare_parameter<std::string>(
      "timestamp_source", "integration_midpoint");
  cfg.sync.min_samples = node.declare_parameter<int64_t>("sync_min_samples", cfg.sync.min_samples);
  cfg.sync.timeout_s = node.declare_parameter<double>("sync_timeout_s", cfg.sync.timeout_s);
  cfg.sync.max_holdover_s = node.declare_parameter<double>(
      "sync_max_holdover_s", cfg.sync.max_holdover_s);
  cfg.sync.max_offset_step_us = node.declare_parameter<double>(
      "sync_max_offset_step_us", cfg.sync.max_offset_step_us);
  cfg.sync.max_clock_step_s = node.declare_parameter<double>("max_clock_step_s", cfg.sync.max_clock_step_s);
  cfg.sync.max_transport_age_s = node.declare_parameter<double>("max_transport_age_s", cfg.sync.max_transport_age_s);
  cfg.max_gap_s = node.declare_parameter<double>("max_gap_s", 0.1);
  cfg.interpolation_max_gap_s = node.declare_parameter<double>(
      "interpolation_max_gap_s", 0.02);
  cfg.min_rate_hz = node.declare_parameter<double>("min_rate_hz", 198.0);
  cfg.gyro_variance = node.declare_parameter<std::vector<double>>(
      "gyro_variance", {-1.0, -1.0, -1.0});
  cfg.accel_variance = node.declare_parameter<std::vector<double>>(
      "accel_variance", {-1.0, -1.0, -1.0});
  if (time_domain != "agent_synced") {
    throw std::invalid_argument(
        "Set input_time_domain=agent_synced and enable UXRCE_DDS_SYNCT=1 on PX4");
  }
  if (timestamp_source != "integration_midpoint") {
    throw std::invalid_argument("timestamp_source must be integration_midpoint");
  }
  if (!node.has_parameter("use_sim_time")) {
    node.declare_parameter<bool>("use_sim_time", false);
  }
  if (node.get_parameter("use_sim_time").as_bool()) {
    throw std::invalid_argument(
        "real-agent time mapping requires use_sim_time=false; replay /spr/imu directly");
  }
  if (cfg.imu_frame_id.empty() || !std::isfinite(cfg.min_rate_hz) || cfg.min_rate_hz <= 0) {
    throw std::invalid_argument("imu_frame_id and finite positive min_rate_hz are required");
  }
  return cfg;
}

int64_t monotonicNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
}

// Preserve the existing DiagnosticArray KeyValue representation so the
// bringup recorder can decode booleans and missing values without a new schema.
std::string diagnosticValue(bool value) { return value ? "True" : "False"; }
std::string diagnosticValue(const std::string &value) { return value; }
std::string diagnosticValue(const char *value) { return value; }
std::string diagnosticValue(double value) {
  std::ostringstream text;
  text << std::setprecision(std::numeric_limits<double>::max_digits10) << value;
  return text.str();
}
std::string diagnosticValue(int64_t value) { return std::to_string(value); }
std::string diagnosticValue(uint64_t value) { return std::to_string(value); }

template <typename T>
std::string diagnosticValue(const std::optional<T> &value) {
  return value ? diagnosticValue(*value) : "None";
}

template <typename T>
void addValue(DiagnosticStatus &status, const char *key, const T &value) {
  diagnostic_msgs::msg::KeyValue entry;
  entry.key = key;
  entry.value = diagnosticValue(value);
  status.values.push_back(std::move(entry));
}

bool timestampBreak(const std::string &reason) {
  return reason == "imu_timestamp_nonmonotonic" ||
         reason == "imu_sample_gap" || reason == "imu_wrong_time_domain_or_stale" ||
         reason == "accel_timestamp_nonmonotonic" ||
         reason == "imu_output_nonmonotonic" ||
         reason == "imu_timestamp_out_of_range" || reason == "imu_stamp_out_of_range";
}

}  // namespace

Px4ImuBridge::Px4ImuBridge()
  : Node("px4_bridge"), config_(readConfig(*this)), sync_(config_.sync),
    assembler_(config_.interpolation_max_gap_s, config_.max_gap_s),
    segment_(sync_.state().segment), max_gap_ns_(std::llround(config_.max_gap_s * 1e9)),
    window_start_ns_(monotonicNs()) {
  // All subscriptions and timers run in the same mutually exclusive group.
  const auto sensor_qos = rclcpp::SensorDataQoS().keep_last(100);
  imu_publisher_ = create_publisher<sensor_msgs::msg::Imu>(config_.imu_topic, sensor_qos);
  diagnostic_publisher_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      config_.diagnostics_topic, rclcpp::SensorDataQoS());
  sensor_subscription_ = create_subscription<SensorCombined>(
      config_.sensor_topic, sensor_qos,
      [this](SensorCombined::ConstSharedPtr message) { sensorCallback(*message); });
  sync_subscription_ = create_subscription<TimesyncStatus>(
      config_.timesync_topic, sensor_qos,
      [this](TimesyncStatus::ConstSharedPtr message) { timesyncCallback(*message); });
  parameter_callback_ = add_on_set_parameters_callback(
      [](const std::vector<rclcpp::Parameter> &parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto &parameter : parameters) {
          if (std::any_of(std::begin(kFixedParameters), std::end(kFixedParameters),
                          [&parameter](const char *name) { return parameter.get_name() == name; })) {
            result.successful = false;
            result.reason = "PX4 IMU configuration is fixed for a continuous run; restart via bringup";
            break;
          }
        }
        return result;
      });
  watchdog_ = create_wall_timer(std::chrono::milliseconds(50), [this]() { watchdog(); });
  diagnostic_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() { publishDiagnostics(); });
  output_.header.frame_id = config_.imu_frame_id;
  // Keep specific force as measured, with no gravity compensation.
  // sensor_msgs/Imu marks missing orientation with -1 and unknown variances with zeros.
  output_.orientation.w = 1.0;
  output_.orientation_covariance[0] = -1.0;
  output_.angular_velocity_covariance = diagonalCovariance(config_.gyro_variance);
  output_.linear_acceleration_covariance = diagonalCovariance(config_.accel_variance);
  RCLCPP_INFO(get_logger(), "Read-only SensorCombined bridge: FRD -> %s FLU, DDS gyro midpoints",
              config_.imu_frame_id.c_str());
}

void Px4ImuBridge::recordDrop(const std::string &reason, uint64_t count) {
  last_rejection_ = reason;
  drops_[reason] += count;
  dropped_count_ += count;
}

void Px4ImuBridge::applySegmentChange() {
  if (segment_ == sync_.state().segment) {
    return;
  }
  segment_ = sync_.state().segment;
  // add() can clear its own queues on a discontinuity. Each input gyro
  // that was neither published nor explicitly dropped was still pending.
  const auto pending = received_count_ - output_count_ - dropped_count_;
  if (pending > 0) {
    recordDrop("pending_on_reset", pending);
  }
  assembler_.reset();
  // Keep the last published stamp across segments and rates across resets.
  last_output_mono_ns_.reset();
  sample_age_us_.reset();
  if (last_event_ != sync_.state().reason) {
    last_event_ = sync_.state().reason;
    RCLCPP_WARN(get_logger(), "IMU continuity event: %s; segment=%llu",
                last_event_.c_str(), static_cast<unsigned long long>(segment_));
    publishDiagnostics(false);
  }
}

void Px4ImuBridge::timesyncCallback(const TimesyncStatus &status) {
  const int64_t ros_ns = now().nanoseconds();
  const int64_t mono_ns = monotonicNs();
  const bool was_ready = sync_.state().ready;
  sync_.observe(status, ros_ns, mono_ns);
  applySegmentChange();
  if (!was_ready && sync_.state().ready) {
    last_event_ = sync_.state().reason;
    RCLCPP_INFO(get_logger(), "DDS time domain ready for IMU samples");
    publishDiagnostics(false);
  }
}

void Px4ImuBridge::sensorCallback(const SensorCombined &message) {
  const int64_t ros_ns = now().nanoseconds();
  const int64_t mono_ns = monotonicNs();
  checkImuTimeout(mono_ns);
  last_input_mono_ns_ = mono_ns;

  // Account for every gyro, including samples received before DDS is ready.
  last_input_ = message;
  ++received_count_;
  ++window_input_count_;
  if (!sync_.state().ready) {
    recordDrop(sync_.state().reason);
    return;
  }

  try {
    // Receipt time only bounds the age of the mapped gyro midpoint.
    const auto midpoint_ns = ImuAssembler::gyroMidpointNs(message);
    sync_.validateSample(midpoint_ns, ros_ns, mono_ns);
    sample_age_us_ = static_cast<double>(ros_ns - midpoint_ns) / 1000.0;

    // Waiting for an acceleration bracket may delay one or more gyros.
    const auto before = assembler_.droppedUnbracketed();
    const auto samples = assembler_.add(message);
    if (assembler_.droppedUnbracketed() > before) {
      recordDrop("unbracketed", assembler_.droppedUnbracketed() - before);
    }
    for (const auto &sample : samples) {
      publishImu(sample, mono_ns);
    }
  } catch (const SampleRejected &error) {
    recordDrop(error.what());
    const bool time_break = timestampBreak(last_rejection_);
    if (time_break || last_rejection_ == "imu_sensor_skew_exceeded" ||
        last_rejection_ == "accelerometer_relative_timestamp_invalid" ||
        last_rejection_ == "imu_invalid_integration_interval" ||
        last_rejection_ == "imu_integration_interval_too_long") {
      ++timestamp_anomaly_count_;
    }
    if (segment_ == sync_.state().segment &&
        (time_break || last_rejection_ == "imu_calibration_changed" ||
         last_rejection_ == "imu_pending_queue_overflow")) {
      sync_.reset(last_rejection_);
    }
    applySegmentChange();
  }
}

void Px4ImuBridge::publishImu(const ImuSample &sample, int64_t mono_ns) {
  if (last_output_ns_ && sample.timestamp_ns <= *last_output_ns_) {
    throw SampleRejected("imu_output_nonmonotonic");
  }
  const int64_t seconds = sample.timestamp_ns / 1'000'000'000;
  if (seconds > std::numeric_limits<int32_t>::max()) {
    throw SampleRejected("imu_stamp_out_of_range");
  }
  output_.header.stamp.sec = static_cast<int32_t>(seconds);
  output_.header.stamp.nanosec = static_cast<uint32_t>(sample.timestamp_ns % 1'000'000'000);
  output_.angular_velocity.x = sample.angular_velocity[0];
  output_.angular_velocity.y = sample.angular_velocity[1];
  output_.angular_velocity.z = sample.angular_velocity[2];
  output_.linear_acceleration.x = sample.linear_acceleration[0];
  output_.linear_acceleration.y = sample.linear_acceleration[1];
  output_.linear_acceleration.z = sample.linear_acceleration[2];
  imu_publisher_->publish(output_);
  ++output_count_;
  ++window_output_count_;
  if (last_output_ns_) {
    max_stamp_gap_ns_ = std::max(max_stamp_gap_ns_, sample.timestamp_ns - *last_output_ns_);
  }
  last_output_ns_ = sample.timestamp_ns;
  last_output_mono_ns_ = mono_ns;
}

void Px4ImuBridge::checkImuTimeout(int64_t mono_ns) {
  if (last_input_mono_ns_ && mono_ns - *last_input_mono_ns_ > max_gap_ns_) {
    last_input_mono_ns_.reset();
    sync_.reset("imu_link_timeout");
  } else if (last_output_mono_ns_ && mono_ns - *last_output_mono_ns_ > max_gap_ns_) {
    // Invalid input must not keep a stale valid output/segment alive.
    sync_.reset("imu_output_timeout");
  }
  applySegmentChange();
}

void Px4ImuBridge::watchdog() {
  const int64_t ros_ns = now().nanoseconds();
  const int64_t mono_ns = monotonicNs();
  sync_.tick(ros_ns, mono_ns);
  checkImuTimeout(mono_ns);
}

std::string Px4ImuBridge::timingWarning() const {
  const auto &state = sync_.state();
  if (!state.ready) {
    return {};
  }
  if (state.high_rtt) {
    return "timesync_high_rtt";
  }
  if (sample_age_us_ && *sample_age_us_ < 0.0) {
    return "imu_stamp_ahead_of_host";
  }
  // Under the round-trip model, asymmetry alone accounts for at most half the RTT.
  if (std::abs(static_cast<double>(*state.offset_residual_us)) > *state.round_trip_time_us / 2.0) {
    return "timesync_offset_residual";
  }
  return {};
}

void Px4ImuBridge::publishDiagnostics(bool update_rate) {
  const int64_t mono_ns = monotonicNs();
  if (update_rate) {
    const double duration_s = static_cast<double>(mono_ns - window_start_ns_) / 1e9;
    input_rate_hz_ = duration_s > 0 ? static_cast<double>(window_input_count_) / duration_s : 0.0;
    rate_hz_ = duration_s > 0 ? static_cast<double>(window_output_count_) / duration_s : 0.0;
    window_input_count_ = 0;
    window_output_count_ = 0;
    window_start_ns_ = mono_ns;
  }

  // Report timing warnings separately from permission to publish.
  const auto &state = sync_.state();
  const auto warning = timingWarning();
  DiagnosticStatus status;
  status.name = "px4_bridge/imu";
  status.hardware_id = "px4_sensor_combined";
  if (!state.ready || !last_input_mono_ns_) {
    status.level = DiagnosticStatus::ERROR;
    status.message = !state.ready ? state.reason : "waiting_for_imu";
  } else if (!last_output_mono_ns_) {
    status.level = DiagnosticStatus::ERROR;
    status.message = "waiting_for_valid_imu";
  } else if (mono_ns - *last_output_mono_ns_ > max_gap_ns_) {
    status.level = DiagnosticStatus::ERROR;
    status.message = "imu_output_timeout";
  } else if (!warning.empty()) {
    status.level = DiagnosticStatus::WARN;
    status.message = warning;
  } else if (rate_hz_ < config_.min_rate_hz) {
    status.level = DiagnosticStatus::WARN;
    status.message = "imu_rate_below_target";
  } else {
    status.level = DiagnosticStatus::OK;
    status.message = "imu_streaming";
  }

  // Time mapping and link observations
  status.values.reserve(48 + drops_.size());
  addValue(status, "event_type", last_event_);
  addValue(status, "segment_id", segment_);
  addValue(status, "sync_state", warning.empty() ? state.reason : warning);
  addValue(status, "publish_allowed", state.ready);
  addValue(status, "sync_ready", state.ready && warning.empty());
  addValue(status, "sync_samples", state.samples);
  addValue(status, "estimated_offset_us", state.estimated_offset_us);
  const std::optional<int64_t> host_minus_px4 = state.estimated_offset_us
      ? std::optional<int64_t>(-*state.estimated_offset_us) : std::nullopt;
  addValue(status, "host_minus_px4_offset_us", host_minus_px4);
  addValue(status, "delta_host_minus_px4_offset_us", state.delta_offset_us);
  addValue(status, "offset_step_us", state.offset_step_us);
  addValue(status, "offset_residual_us", state.offset_residual_us);
  addValue(status, "round_trip_time_us", state.round_trip_time_us);
  addValue(status, "high_rtt", state.high_rtt);
  addValue(status, "high_rtt_count", state.high_rtt_count);
  addValue(status, "future_sample_count", state.future_sample_count);
  addValue(status, "sync_uncertainty_us", state.uncertainty_us);
  addValue(status, "sync_protocol", "uxrce_dds_timesync_status");

  // Measurement conventions
  addValue(status, "timestamp_mode", "agent_synced_no_second_offset");
  addValue(status, "timestamp_source", "gyro_integration_end_minus_half_dt");
  addValue(status, "acceleration_time_policy", "linear_interpolation_to_gyro_midpoint_no_extrapolation");
  addValue(status, "frame_id", config_.imu_frame_id);
  addValue(status, "frame_conversion", "FRD_to_FLU_diag_1_minus1_minus1");
  addValue(status, "orientation_available", false);
  addValue(status, "gyro_covariance_known", output_.angular_velocity_covariance[0] > 0.0);
  addValue(status, "accel_covariance_known", output_.linear_acceleration_covariance[0] > 0.0);

  // Stream statistics and the latest raw integration fields
  addValue(status, "rate_hz", rate_hz_);
  addValue(status, "input_rate_hz", input_rate_hz_);
  addValue(status, "received_count", received_count_);
  addValue(status, "output_count", output_count_);
  addValue(status, "dropped_count", dropped_count_);
  addValue(status, "pending_gyros", static_cast<uint64_t>(assembler_.pendingGyros()));
  addValue(status, "max_stamp_gap_ns", max_stamp_gap_ns_);
  addValue(status, "timestamp_anomaly_count", timestamp_anomaly_count_);
  addValue(status, "sample_age_us", sample_age_us_);
  addValue(status, "last_sample_ns", last_output_ns_);
  const std::optional<double> output_age_s = last_output_mono_ns_
      ? std::optional<double>(static_cast<double>(mono_ns - *last_output_mono_ns_) / 1e9) : std::nullopt;
  addValue(status, "last_output_age_s", output_age_s);
  addValue(status, "last_rejection", last_rejection_);
  addValue(status, "px4_msgs_revision", kPx4MsgsRevision);
  if (last_input_) {
    addValue(status, "last_input_timestamp_us", last_input_->timestamp);
    addValue(status, "last_gyro_integral_dt_us", static_cast<uint64_t>(last_input_->gyro_integral_dt));
    addValue(status, "last_accel_integral_dt_us", static_cast<uint64_t>(last_input_->accelerometer_integral_dt));
    addValue(status, "last_accel_timestamp_relative_us", static_cast<int64_t>(last_input_->accelerometer_timestamp_relative));
    addValue(status, "gyro_calibration_count", static_cast<uint64_t>(last_input_->gyro_calibration_count));
    addValue(status, "accel_calibration_count", static_cast<uint64_t>(last_input_->accel_calibration_count));
  }
  for (const auto &entry : drops_) {
    const std::string key = "dropped_" + entry.first;
    addValue(status, key.c_str(), entry.second);
  }
  diagnostic_msgs::msg::DiagnosticArray message;
  message.header.stamp = now();
  message.status.push_back(std::move(status));
  diagnostic_publisher_->publish(message);
}

}  // namespace px4_bridge

int main(int argc, char **argv) {
  int result = 0;
  try {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<px4_bridge::Px4ImuBridge>());
  } catch (const std::exception &error) {
    RCLCPP_FATAL(rclcpp::get_logger("px4_bridge"), "%s", error.what());
    result = 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return result;
}
