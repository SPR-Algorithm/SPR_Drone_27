#pragma once

#include "conversion.hpp"

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

namespace px4_bridge {

/// @brief ROS parameters fixed for the lifetime of the IMU stream.
struct BridgeConfig {
  std::string sensor_topic;
  std::string timesync_topic;
  std::string imu_topic;
  std::string diagnostics_topic;
  std::string imu_frame_id;
  TimeSyncConfig sync;
  double max_gap_s;
  double interpolation_max_gap_s;
  double min_rate_hz;
  std::vector<double> gyro_variance;
  std::vector<double> accel_variance;
};

/**
 * @brief Publish PX4 SensorCombined measurements in the ROS FLU body frame.
 *
 * The callbacks share one ordered stream. A discontinuity clears interpolation
 * history, while the last published timestamp remains a lower bound.
 */
class Px4ImuBridge final : public rclcpp::Node {
public:
  Px4ImuBridge();

private:
  using SensorCombined = px4_msgs::msg::SensorCombined;
  using TimesyncStatus = px4_msgs::msg::TimesyncStatus;

  // ROS callbacks
  void timesyncCallback(const TimesyncStatus &status);
  void sensorCallback(const SensorCombined &message);
  void watchdog();

  // Stream continuity and publication
  void checkImuTimeout(int64_t mono_ns);
  void applySegmentChange();
  /// Reject timestamps outside ROS range or at or before the previous output.
  void publishImu(const ImuSample &sample, int64_t mono_ns);

  // Diagnostics
  void recordDrop(const std::string &reason, uint64_t count = 1);
  /// Timing warnings describe the current observation and never change the stream.
  std::string timingWarning() const;
  /// Event reports leave the running rate window intact.
  void publishDiagnostics(bool update_rate = true);

  // DDS time domain and IMU interpolation
  const BridgeConfig config_;
  TimeSyncGate sync_;
  ImuAssembler assembler_;
  uint64_t segment_;
  const int64_t max_gap_ns_;
  std::optional<int64_t> last_input_mono_ns_;
  std::optional<int64_t> last_output_mono_ns_;
  std::optional<int64_t> last_output_ns_;
  sensor_msgs::msg::Imu output_;

  // Cumulative counts and latest observations across segments
  uint64_t received_count_ = 0;
  uint64_t output_count_ = 0;
  uint64_t dropped_count_ = 0;
  uint64_t timestamp_anomaly_count_ = 0;
  int64_t max_stamp_gap_ns_ = 0;
  std::optional<SensorCombined> last_input_;
  std::optional<double> sample_age_us_;
  std::map<std::string, uint64_t> drops_{{"unbracketed", 0}};
  std::string last_rejection_;
  std::string last_event_ = "waiting_for_dds_timesync";

  // One-second rate window on the steady clock
  uint64_t window_input_count_ = 0;
  uint64_t window_output_count_ = 0;
  int64_t window_start_ns_;
  double input_rate_hz_ = 0.0;
  double rate_hz_ = 0.0;

  // ROS interfaces
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostic_publisher_;
  rclcpp::Subscription<SensorCombined>::SharedPtr sensor_subscription_;
  rclcpp::Subscription<TimesyncStatus>::SharedPtr sync_subscription_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
  rclcpp::TimerBase::SharedPtr watchdog_;
  rclcpp::TimerBase::SharedPtr diagnostic_timer_;
};

}  // namespace px4_bridge
