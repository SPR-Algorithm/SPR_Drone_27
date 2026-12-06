#include "conversion.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace px4_bridge {
namespace {

constexpr std::size_t kPendingSamples = 64;
constexpr int64_t kNanosecondsPerMicrosecond = 1000;
constexpr const char *kInvalidTimeSyncConfig =
  "timesync sample count and finite positive limits are required";

bool checkedAdd(int64_t left, int64_t right, int64_t &result) {
  if ((right > 0 && left > std::numeric_limits<int64_t>::max() - right) ||
      (right < 0 && left < std::numeric_limits<int64_t>::min() - right)) {
    return false;
  }
  result = left + right;
  return true;
}

bool checkedSubtract(int64_t left, int64_t right, int64_t &result) {
  if ((right > 0 && left < std::numeric_limits<int64_t>::min() + right) ||
      (right < 0 && left > std::numeric_limits<int64_t>::max() + right)) {
    return false;
  }
  result = left - right;
  return true;
}

// Unsigned subtraction represents the full distance even across the signed
// range, where std::abs(left - right) would overflow.
uint64_t distance(int64_t left, int64_t right) {
  return left >= right ? static_cast<uint64_t>(left) - static_cast<uint64_t>(right) :
    static_cast<uint64_t>(right) - static_cast<uint64_t>(left);
}

bool microsecondsToNanoseconds(uint64_t timestamp_us, int64_t &result) {
  if (timestamp_us > static_cast<uint64_t>(std::numeric_limits<int64_t>::max()) /
      kNanosecondsPerMicrosecond) {
    return false;
  }
  result = static_cast<int64_t>(timestamp_us) * kNanosecondsPerMicrosecond;
  return true;
}

int64_t secondsToNanoseconds(double seconds, const char *error) {
  if (!std::isfinite(seconds) || seconds <= 0.0) {
    throw std::invalid_argument(error);
  }
  // Match Python round() (ties to even) for the positive duration limits.
  const double scaled = seconds * 1e9;
  double rounded = std::floor(scaled);
  const double fraction = scaled - rounded;
  if (fraction > 0.5 || (fraction == 0.5 && std::fmod(rounded, 2.0) != 0.0)) {
    rounded += 1.0;
  }
  if (!std::isfinite(rounded) ||
      static_cast<long double>(rounded) > std::numeric_limits<int64_t>::max()) {
    throw std::invalid_argument(error);
  }
  return static_cast<int64_t>(rounded);
}

bool positiveFinite(double value) {
  return std::isfinite(value) && value > 0.0;
}

}  // namespace

Vector3 frdToFlu(const Vector3 &vector) {
  if (!std::all_of(vector.begin(), vector.end(), [](double value) { return std::isfinite(value); })) {
    throw SampleRejected("nonfinite_or_invalid_vector");
  }
  return {vector[0], -vector[1], -vector[2]};
}

Covariance diagonalCovariance(const std::vector<double> &variance) {
  if (variance.size() != 3) {
    throw std::invalid_argument("variance must contain three diagonal entries");
  }
  Covariance result{};
  if (std::all_of(variance.begin(), variance.end(), [](double value) { return value == -1.0; })) {
    return result;
  }
  if (!std::all_of(variance.begin(), variance.end(), positiveFinite)) {
    throw std::invalid_argument("variance must be three positive values or three -1 values");
  }
  result[0] = variance[0];
  result[4] = variance[1];
  result[8] = variance[2];
  return result;
}

TimeSyncGate::TimeSyncGate(const TimeSyncConfig &config)
  : config_(config),
    timeout_ns_(secondsToNanoseconds(config.timeout_s, kInvalidTimeSyncConfig)),
    max_clock_step_ns_(secondsToNanoseconds(config.max_clock_step_s, kInvalidTimeSyncConfig)),
    max_age_ns_(secondsToNanoseconds(config.max_transport_age_s, kInvalidTimeSyncConfig)) {
  if (config.min_samples < 1 || !positiveFinite(config.max_uncertainty_us) ||
      !positiveFinite(config.max_offset_step_us)) {
    throw std::invalid_argument(kInvalidTimeSyncConfig);
  }
  reset("waiting_for_dds_timesync");
}

const TimeSyncState &TimeSyncGate::state() const {
  return state_;
}

void TimeSyncGate::reset(std::string reason) {
  const uint64_t segment = state_.segment + 1;
  state_ = TimeSyncState{};
  state_.segment = segment;
  state_.reason = std::move(reason);
  last_status_mono_ns_.reset();
  last_boot_stamp_us_.reset();
  initial_offset_us_.reset();
}

bool TimeSyncGate::tick(int64_t ros_ns, int64_t mono_ns) {
  if (last_ros_ns_) {
    int64_t ros_delta = 0;
    int64_t mono_delta = 0;
    if (!checkedSubtract(ros_ns, *last_ros_ns_, ros_delta) ||
        !checkedSubtract(mono_ns, *last_mono_ns_, mono_delta) ||
        distance(ros_delta, mono_delta) > static_cast<uint64_t>(max_clock_step_ns_)) {
      reset("host_clock_jump");
    }
  }
  last_ros_ns_ = ros_ns;
  last_mono_ns_ = mono_ns;
  if (last_status_mono_ns_) {
    int64_t elapsed = 0;
    if (!checkedSubtract(mono_ns, *last_status_mono_ns_, elapsed) || elapsed > timeout_ns_) {
      reset("timesync_timeout");
    }
  }
  return state_.ready;
}

bool TimeSyncGate::observe(const px4_msgs::msg::TimesyncStatus &status,
                          int64_t ros_ns, int64_t mono_ns) {
  tick(ros_ns, mono_ns);
  if (status.source_protocol != px4_msgs::msg::TimesyncStatus::SOURCE_PROTOCOL_DDS) {
    reset("timesync_not_dds");
    return false;
  }
  int64_t stamp_ns = 0;
  int64_t remote_ns = 0;
  int64_t boot_us = 0;
  // DDS rewrites timestamp, but leaves remote_timestamp and offset fields alone.
  // Check the uint64 wire timestamps before casting or multiplying by 1000.
  if (!microsecondsToNanoseconds(status.timestamp, stamp_ns) ||
      !microsecondsToNanoseconds(status.remote_timestamp, remote_ns) ||
      status.timestamp == 0 ||
      !checkedAdd(static_cast<int64_t>(status.timestamp), status.estimated_offset, boot_us) ||
      boot_us < 0 || distance(stamp_ns, ros_ns) > static_cast<uint64_t>(max_age_ns_) ||
      distance(remote_ns, ros_ns) > static_cast<uint64_t>(max_age_ns_)) {
    reset("timesync_wrong_time_domain_or_stale");
    return false;
  }
  const int64_t stamp_us = static_cast<int64_t>(status.timestamp);
  const int64_t offset_us = status.estimated_offset;
  if (state_.last_status_stamp_us &&
      (stamp_us <= *state_.last_status_stamp_us || boot_us <= *last_boot_stamp_us_)) {
    reset("timesync_nonmonotonic_or_px4_restart");
    return false;
  }
  // This is the observable packet/filter uncertainty budget, not a measurement
  // of ground-truth synchronization accuracy.
  const double uncertainty = static_cast<double>(status.round_trip_time) / 2.0 +
    static_cast<double>(distance(status.observed_offset, offset_us));
  if (uncertainty > config_.max_uncertainty_us) {
    reset("timesync_uncertainty_exceeded");
    state_.uncertainty_us = uncertainty;
    return false;
  }
  if (state_.estimated_offset_us &&
      static_cast<long double>(distance(offset_us, *state_.estimated_offset_us)) >
      config_.max_offset_step_us) {
    reset("timesync_offset_jump");
    return false;
  }
  if (!initial_offset_us_) {
    initial_offset_us_ = offset_us;
  }
  int64_t delta_offset_us = 0;
  if (!checkedSubtract(*initial_offset_us_, offset_us, delta_offset_us)) {
    reset("timesync_offset_out_of_range");
    return false;
  }
  state_.estimated_offset_us = offset_us;
  // Host-minus-PX4 sign; informational because firmware already applied it.
  state_.delta_offset_us = delta_offset_us;
  state_.uncertainty_us = uncertainty;
  state_.round_trip_time_us = status.round_trip_time;
  state_.last_status_stamp_us = stamp_us;
  last_boot_stamp_us_ = boot_us;
  last_status_mono_ns_ = mono_ns;
  if (state_.samples < std::numeric_limits<int64_t>::max()) {
    ++state_.samples;
  }
  state_.ready = state_.samples >= config_.min_samples;
  state_.reason = state_.ready ? "synchronized" : "timesync_converging";
  return state_.ready;
}

int64_t TimeSyncGate::validateSample(int64_t stamp_ns, int64_t ros_ns, int64_t mono_ns) {
  if (!tick(ros_ns, mono_ns)) {
    throw SampleRejected(state_.reason);
  }
  int64_t age_ns = 0;
  if (!checkedSubtract(ros_ns, stamp_ns, age_ns) ||
      static_cast<long double>(age_ns) < -static_cast<long double>(config_.max_uncertainty_us) * 1000 ||
      age_ns > max_age_ns_) {
    reset("imu_wrong_time_domain_or_stale");
    throw SampleRejected(state_.reason);
  }
  return stamp_ns;
}

ImuAssembler::ImuAssembler(double interpolation_max_gap_s, double max_gap_s)
  : interpolation_max_gap_ns_(secondsToNanoseconds(interpolation_max_gap_s,
                                                  "IMU gap limits must be positive")),
    max_gap_ns_(secondsToNanoseconds(max_gap_s, "IMU gap limits must be positive")) {
  reset();
}

void ImuAssembler::reset() {
  accels_.clear();
  gyros_.clear();
  last_input_ns_.reset();
  last_output_ns_.reset();
  calibration_counts_.reset();
  dropped_unbracketed_ = 0;
}

int64_t ImuAssembler::gyroMidpointNs(const px4_msgs::msg::SensorCombined &message) {
  int64_t endpoint_ns = 0;
  if (!microsecondsToNanoseconds(message.timestamp, endpoint_ns)) {
    throw SampleRejected("imu_timestamp_out_of_range");
  }
  return endpoint_ns - static_cast<int64_t>(message.gyro_integral_dt) * 500;
}

std::vector<ImuSample> ImuAssembler::add(const px4_msgs::msg::SensorCombined &message) {
  if (message.accelerometer_timestamp_relative ==
      px4_msgs::msg::SensorCombined::RELATIVE_TIMESTAMP_INVALID) {
    throw SampleRejected("accelerometer_relative_timestamp_invalid");
  }
  if (message.accelerometer_clipping || message.gyro_clipping) {
    throw SampleRejected("imu_clipping");
  }
  const int64_t gyro_dt = message.gyro_integral_dt;
  const int64_t accel_dt = message.accelerometer_integral_dt;
  if (gyro_dt <= 0 || accel_dt <= 0) {
    throw SampleRejected("imu_invalid_integration_interval");
  }
  if (std::max(gyro_dt, accel_dt) * 1000 > max_gap_ns_) {
    throw SampleRejected("imu_integration_interval_too_long");
  }
  const int64_t gyro_ns = gyroMidpointNs(message);
  int64_t endpoint_ns = 0;
  int64_t accel_endpoint_ns = 0;
  int64_t accel_ns = 0;
  if (!microsecondsToNanoseconds(message.timestamp, endpoint_ns) ||
      !checkedAdd(endpoint_ns, static_cast<int64_t>(message.accelerometer_timestamp_relative) * 1000,
                  accel_endpoint_ns) ||
      !checkedSubtract(accel_endpoint_ns, accel_dt * 500, accel_ns)) {
    throw SampleRejected("imu_timestamp_out_of_range");
  }
  if (std::min(gyro_ns, accel_ns) <= 0) {
    throw SampleRejected("imu_nonpositive_sample_time");
  }
  if (distance(gyro_ns, accel_ns) > static_cast<uint64_t>(interpolation_max_gap_ns_)) {
    throw SampleRejected("imu_sensor_skew_exceeded");
  }
  const Vector3 gyro = frdToFlu({message.gyro_rad[0], message.gyro_rad[1], message.gyro_rad[2]});
  const Vector3 accel = frdToFlu({message.accelerometer_m_s2[0], message.accelerometer_m_s2[1],
                                message.accelerometer_m_s2[2]});
  const auto counts = std::make_pair(message.gyro_calibration_count, message.accel_calibration_count);
  if (calibration_counts_ && counts != *calibration_counts_) {
    reset();
    throw SampleRejected("imu_calibration_changed");
  }
  calibration_counts_ = counts;
  if (last_input_ns_) {
    if (gyro_ns <= *last_input_ns_) {
      reset();
      throw SampleRejected("imu_timestamp_nonmonotonic");
    }
    if (gyro_ns - *last_input_ns_ > max_gap_ns_) {
      reset();
      throw SampleRejected("imu_sample_gap");
    }
  }
  last_input_ns_ = gyro_ns;
  if (!accels_.empty() && accel_ns < accels_.back().first) {
    reset();
    throw SampleRejected("accel_timestamp_nonmonotonic");
  }
  if (accels_.empty() || accel_ns != accels_.back().first) {
    if (accels_.size() == kPendingSamples) {
      accels_.pop_front();
    }
    accels_.emplace_back(accel_ns, accel);
  }
  if (gyros_.size() == kPendingSamples) {
    throw SampleRejected("imu_pending_queue_overflow");
  }
  gyros_.emplace_back(gyro_ns, gyro);
  std::vector<ImuSample> result;
  while (!gyros_.empty() && !accels_.empty()) {
    const auto target = gyros_.front();
    const int64_t target_ns = target.first;
    if (accels_.front().first > target_ns) {
      gyros_.pop_front();
      ++dropped_unbracketed_;
      continue;
    }
    while (accels_.size() > 1 && accels_[1].first <= target_ns) {
      accels_.pop_front();
    }
    const auto &left = accels_.front();
    int64_t span = 0;
    Vector3 interpolated;
    if (left.first == target_ns) {
      interpolated = left.second;
    } else if (accels_.size() > 1) {
      const auto &right = accels_[1];
      span = right.first - left.first;
      if (span > interpolation_max_gap_ns_) {
        gyros_.pop_front();
        ++dropped_unbracketed_;
        continue;
      }
      const double fraction = static_cast<double>(target_ns - left.first) / static_cast<double>(span);
      for (std::size_t axis = 0; axis < interpolated.size(); ++axis) {
        interpolated[axis] = left.second[axis] + fraction * (right.second[axis] - left.second[axis]);
      }
    } else {
      break;  // Wait for a future acceleration sample; never extrapolate.
    }
    gyros_.pop_front();
    if (last_output_ns_ && target_ns <= *last_output_ns_) {
      throw SampleRejected("imu_output_nonmonotonic");
    }
    last_output_ns_ = target_ns;
    result.push_back({target_ns, target.second, interpolated, span});
  }
  return result;
}

uint64_t ImuAssembler::droppedUnbracketed() const {
  return dropped_unbracketed_;
}

std::size_t ImuAssembler::pendingGyros() const {
  return gyros_.size();
}

std::size_t ImuAssembler::pendingAccels() const {
  return accels_.size();
}

}  // namespace px4_bridge
