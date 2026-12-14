#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <px4_msgs/msg/sensor_combined.hpp>
#include <px4_msgs/msg/timesync_status.hpp>

namespace px4_bridge {

using Vector3 = std::array<double, 3>;
using Covariance = std::array<double, 9>;

inline constexpr char kPx4MsgsRevision[] = "392e831c1f659429ca83902e66820d7094591410";

class SampleRejected : public std::runtime_error {
public:
  using std::runtime_error::runtime_error;
};

Vector3 frdToFlu(const Vector3 &vector);
Covariance diagonalCovariance(const std::vector<double> &variance);

/// @brief Limits for checking the continuity of the PX4 to Agent time mapping.
struct TimeSyncConfig {
  int64_t min_samples = 2;
  double timeout_s = 2.5;
  double max_holdover_s = 10.0;
  double max_offset_step_us = 1000.0;
  double max_clock_step_s = 0.01;
  double max_transport_age_s = 0.2;
};

/// @brief Current DDS time segment and the most recent timing diagnostics.
struct TimeSyncState {
  uint64_t segment = 0;
  int64_t samples = 0;
  /// Permits publishing in the Agent time domain. Clock accuracy remains unknown.
  bool ready = false;
  std::string reason;
  std::optional<int64_t> delta_offset_us;
  std::optional<int64_t> last_status_stamp_us;
  // Latest DDS observation and lifetime counters survive segment resets.
  std::optional<int64_t> estimated_offset_us;
  std::optional<int64_t> offset_step_us;
  std::optional<int64_t> offset_residual_us;
  std::optional<int64_t> round_trip_time_us;
  std::optional<double> uncertainty_us;
  bool high_rtt = false;
  uint64_t high_rtt_count = 0;
  uint64_t future_sample_count = 0;
};

/**
 * @brief Check timestamps already mapped to Agent time by PX4 DDS.
 *
 * ros_ns is the host ROS clock. mono_ns is the steady clock used for timeouts.
 * Every continuity failure starts a new segment and requires fresh DDS status.
 */
class TimeSyncGate {
public:
  explicit TimeSyncGate(const TimeSyncConfig &config = {});
  const TimeSyncState &state() const;
  void reset(std::string reason);

  /// Check for a clock jump or timeout even when the input streams are idle.
  bool tick(int64_t ros_ns, int64_t mono_ns);
  /// @return Whether IMU samples may be published after this DDS observation.
  bool observe(const px4_msgs::msg::TimesyncStatus &status,
               int64_t ros_ns, int64_t mono_ns);
  /// Return the unchanged gyro midpoint in ns or throw SampleRejected.
  int64_t validateSample(int64_t stamp_ns, int64_t ros_ns, int64_t mono_ns);

private:
  // Time-domain limits
  TimeSyncConfig config_;
  int64_t timeout_ns_;
  int64_t holdover_ns_;
  int64_t max_clock_step_ns_;
  int64_t max_age_ns_;

  // Host clocks and DDS history for this segment
  TimeSyncState state_;
  int64_t mapped_lead_ns_ = 0;
  std::optional<int64_t> last_ros_ns_;
  std::optional<int64_t> last_mono_ns_;
  std::optional<int64_t> last_status_mono_ns_;
  std::optional<int64_t> last_filter_candidate_ns_;
  std::optional<int64_t> last_remote_ns_;
  std::optional<int64_t> last_boot_stamp_us_;
  std::optional<int64_t> initial_offset_us_;
};

/// @brief FLU body rates (rad/s) and specific force (m/s²) at the gyro midpoint.
struct ImuSample {
  int64_t timestamp_ns;
  Vector3 angular_velocity;
  Vector3 linear_acceleration;
  int64_t interpolation_span_ns;
};

/// @brief Align PX4 specific force to gyro integration midpoints without extrapolation.
class ImuAssembler {
public:
  explicit ImuAssembler(double interpolation_max_gap_s = 0.02, double max_gap_s = 0.1);
  /// Discard pending samples and interpolation history at segment boundaries.
  void reset();
  /// PX4 v1.16 reports the integration end in µs. Preserve half-µs midpoints.
  static int64_t gyroMidpointNs(const px4_msgs::msg::SensorCombined &message);
  /// @return All newly bracketed samples, possibly empty while awaiting acceleration.
  std::vector<ImuSample> add(const px4_msgs::msg::SensorCombined &message);
  uint64_t droppedUnbracketed() const;
  std::size_t pendingGyros() const;
  std::size_t pendingAccels() const;

private:
  using TimedVector = std::pair<int64_t, Vector3>;

  // Interpolation buffers, keyed by integration midpoint in ns
  int64_t interpolation_max_gap_ns_;
  int64_t max_gap_ns_;
  std::deque<TimedVector> accels_;
  std::deque<TimedVector> gyros_;

  // Sample continuity within the current segment
  std::optional<int64_t> last_input_ns_;
  std::optional<uint64_t> last_endpoint_us_;
  std::optional<int64_t> last_output_ns_;
  std::optional<std::pair<uint8_t, uint8_t>> calibration_counts_;
  uint64_t dropped_unbracketed_ = 0;
};

}  // namespace px4_bridge
