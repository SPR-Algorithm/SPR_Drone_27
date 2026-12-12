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

inline constexpr char kPx4MsgsRevision[] = "18cbccedb6c304b180bca8e81a4a601758fc9de9";

class SampleRejected : public std::runtime_error {
public:
  using std::runtime_error::runtime_error;
};

Vector3 frdToFlu(const Vector3 &vector);
Covariance diagonalCovariance(const std::vector<double> &variance);

struct TimeSyncConfig {
  int64_t min_samples = 20;
  double max_uncertainty_us = 1000.0;
  double timeout_s = 2.5;
  double max_offset_step_us = 1000.0;
  double max_clock_step_s = 0.01;
  double max_transport_age_s = 0.2;
};

struct TimeSyncState {
  uint64_t segment = 0;
  int64_t samples = 0;
  bool ready = false;
  std::string reason;
  std::optional<int64_t> estimated_offset_us;
  std::optional<int64_t> delta_offset_us;
  std::optional<int64_t> round_trip_time_us;
  std::optional<double> uncertainty_us;
  std::optional<int64_t> last_status_stamp_us;
};

// PX4 DDS already maps sample timestamps to agent time. Observe the opposite-
// signed PX4-minus-agent offset for continuity; never apply it a second time.
// https://github.com/PX4/PX4-Autopilot/blob/v1.15.2/Tools/msg/templates/ucdr/msg.h.em
// https://github.com/PX4/PX4-Autopilot/blob/v1.15.2/src/lib/timesync/Timesync.cpp
class TimeSyncGate {
public:
  explicit TimeSyncGate(const TimeSyncConfig &config = {});
  const TimeSyncState &state() const;
  void reset(std::string reason);
  bool tick(int64_t ros_ns, int64_t mono_ns);
  bool observe(const px4_msgs::msg::TimesyncStatus &status,
               int64_t ros_ns, int64_t mono_ns);
  int64_t validateSample(int64_t stamp_ns, int64_t ros_ns, int64_t mono_ns);

private:
  TimeSyncConfig config_;
  int64_t timeout_ns_;
  int64_t max_clock_step_ns_;
  int64_t max_age_ns_;
  TimeSyncState state_;
  std::optional<int64_t> last_ros_ns_;
  std::optional<int64_t> last_mono_ns_;
  std::optional<int64_t> last_status_mono_ns_;
  std::optional<int64_t> last_boot_stamp_us_;
  std::optional<int64_t> initial_offset_us_;
};

struct ImuSample {
  int64_t timestamp_ns;
  Vector3 angular_velocity;
  Vector3 linear_acceleration;
  int64_t interpolation_span_ns;
};

// Gyro and acceleration timestamps denote integration ends in PX4 v1.15.2.
// Interpolate acceleration at gyro integration midpoints without extrapolation.
// https://github.com/PX4/PX4-Autopilot/blob/v1.15.2/src/modules/sensors/voted_sensors_update.cpp
class ImuAssembler {
public:
  explicit ImuAssembler(double interpolation_max_gap_s = 0.02, double max_gap_s = 0.1);
  void reset();
  static int64_t gyroMidpointNs(const px4_msgs::msg::SensorCombined &message);
  std::vector<ImuSample> add(const px4_msgs::msg::SensorCombined &message);
  uint64_t droppedUnbracketed() const;
  std::size_t pendingGyros() const;
  std::size_t pendingAccels() const;

private:
  using TimedVector = std::pair<int64_t, Vector3>;
  int64_t interpolation_max_gap_ns_;
  int64_t max_gap_ns_;
  std::deque<TimedVector> accels_;
  std::deque<TimedVector> gyros_;
  std::optional<int64_t> last_input_ns_;
  std::optional<int64_t> last_output_ns_;
  std::optional<std::pair<uint8_t, uint8_t>> calibration_counts_;
  uint64_t dropped_unbracketed_ = 0;
};

}  // namespace px4_bridge
