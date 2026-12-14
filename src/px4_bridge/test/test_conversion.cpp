#include "conversion.hpp"

#include <cmath>
#include <cstdint>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

using px4_bridge::ImuAssembler;
using px4_bridge::SampleRejected;
using px4_bridge::TimeSyncConfig;
using px4_bridge::TimeSyncGate;
using px4_bridge::Vector3;
using px4_msgs::msg::SensorCombined;
using px4_msgs::msg::TimesyncStatus;

constexpr int64_t kEpochUs = 1790000000000000LL;
constexpr int64_t kOffsetUs = -kEpochUs + 1000000;

void check(bool condition, const std::string &message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

void checkVector(const Vector3 &actual, const Vector3 &expected) {
  for (std::size_t i = 0; i < actual.size(); ++i) {
    check(std::abs(actual[i] - expected[i]) < 1e-6, "unexpected vector component");
  }
}

template<typename Action>
void expectRejected(Action action, const std::string &reason = "") {
  try {
    action();
  } catch (const SampleRejected &error) {
    check(std::string(error.what()).find(reason) != std::string::npos,
          "unexpected rejection: " + std::string(error.what()));
    return;
  }
  throw std::runtime_error("expected SampleRejected: " + reason);
}

template<typename Action>
void expectInvalidArgument(Action action) {
  try {
    action();
  } catch (const std::invalid_argument &) {
    return;
  }
  throw std::runtime_error("expected invalid_argument");
}

TimesyncStatus status(int64_t stamp_us = kEpochUs) {
  TimesyncStatus result;
  result.timestamp = stamp_us;
  result.source_protocol = 2;
  result.remote_timestamp = stamp_us;
  result.estimated_offset = kOffsetUs;
  result.observed_offset = kOffsetUs + 10;
  result.round_trip_time = 400;
  return result;
}

SensorCombined sensor(int64_t timestamp_us = kEpochUs) {
  SensorCombined result;
  result.timestamp = timestamp_us;
  result.gyro_rad = {1.0F, 2.0F, 3.0F};
  result.gyro_integral_dt = 5000;
  result.accelerometer_timestamp_relative = 0;
  result.accelerometer_m_s2 = {4.0F, 5.0F, -9.81F};
  result.accelerometer_integral_dt = 5000;
  return result;
}

TimeSyncGate readyGate(double uncertainty_us = 1000.0) {
  TimeSyncConfig config;
  config.min_samples = 2;
  config.max_uncertainty_us = uncertainty_us;
  TimeSyncGate gate(config);
  check(!gate.observe(status(), kEpochUs * 1000, 0), "first status must converge");
  check(gate.observe(status(kEpochUs + 1000), (kEpochUs + 1000) * 1000, 1000000),
        "second valid status must synchronize");
  return gate;
}

void testFrameAndCovariance() {
  checkVector(px4_bridge::frdToFlu({1, 0, 0}), {1, 0, 0});
  checkVector(px4_bridge::frdToFlu({0, 1, 0}), {0, -1, 0});
  checkVector(px4_bridge::frdToFlu({0, 0, 1}), {0, 0, -1});
  checkVector(px4_bridge::frdToFlu({0, 0, -9.81}), {0, 0, 9.81});
  expectRejected([] { px4_bridge::frdToFlu({std::numeric_limits<double>::quiet_NaN(), 0, 0}); });
  check(px4_bridge::diagonalCovariance({-1, -1, -1}) == px4_bridge::Covariance{},
        "unknown covariance must be all zero");
  const px4_bridge::Covariance expected{1, 0, 0, 0, 2, 0, 0, 0, 3};
  check(px4_bridge::diagonalCovariance({1, 2, 3}) == expected, "covariance diagonal");
  for (const auto &invalid : std::vector<std::vector<double>>{
      {0, 0, 0}, {-1, 2, 3}, {1, 2}, {std::numeric_limits<double>::quiet_NaN(), 1, 1}}) {
    expectInvalidArgument([&invalid] { px4_bridge::diagonalCovariance(invalid); });
  }
}

void testAgentTimeIsNotOffsetTwice() {
  auto gate = readyGate();
  const int64_t stamp_ns = (kEpochUs + 1000) * 1000 - 2500000;
  check(gate.validateSample(stamp_ns, (kEpochUs + 1000) * 1000, 1000000) == stamp_ns,
        "DDS agent time must be preserved exactly");
  check(gate.state().estimated_offset_us == kOffsetUs, "offset metadata");
  check(gate.state().uncertainty_us == 210.0, "uncertainty metadata");
  check(gate.state().round_trip_time_us == 400, "round-trip metadata");
}

void testInvalidTimeSyncFailsClosed() {
  using Mutation = std::function<void(TimesyncStatus &)>;
  const std::vector<std::pair<Mutation, std::string>> cases{
    {[](auto &message) { message.source_protocol = 1; }, "timesync_not_dds"},
    {[](auto &message) { message.round_trip_time = 2002; }, "timesync_uncertainty_exceeded"},
    {[](auto &message) { message.observed_offset = kOffsetUs + 900; }, "timesync_uncertainty_exceeded"},
    {[](auto &message) { message.timestamp = 1000000; }, "timesync_wrong_time_domain_or_stale"},
    {[](auto &message) { message.remote_timestamp = 1000000; }, "timesync_wrong_time_domain_or_stale"},
  };
  for (const auto &entry : cases) {
    auto gate = readyGate();
    auto message = status(kEpochUs + 2000);
    entry.first(message);
    check(!gate.observe(message, (kEpochUs + 2000) * 1000, 2000000), "invalid status accepted");
    check(!gate.state().ready && gate.state().reason == entry.second, "wrong timesync rejection");
  }
}

void testMissingSyncAndTimeout() {
  TimeSyncConfig config;
  config.min_samples = 2;
  TimeSyncGate missing(config);
  expectRejected([&missing] { missing.validateSample(kEpochUs * 1000, kEpochUs * 1000, 0); });
  auto gate = readyGate();
  const auto segment = gate.state().segment;
  check(!gate.tick((kEpochUs + 3000000) * 1000, 3000000000), "expired synchronization accepted");
  check(gate.state().reason == "timesync_timeout" && gate.state().segment > segment,
        "timeout must start a new segment");
  check(!gate.observe(status(kEpochUs + 3001000), (kEpochUs + 3001000) * 1000, 3001000000),
        "reconnection must reconverge");
}

void testClockAndOffsetDiscontinuities() {
  auto gate = readyGate();
  gate.tick((kEpochUs + 1002000) * 1000, 2000000);
  check(!gate.state().ready && gate.state().reason == "host_clock_jump", "host step accepted");
  gate = readyGate();
  auto changed = status(kEpochUs + 2000);
  changed.estimated_offset = kOffsetUs + 2000;
  changed.observed_offset = changed.estimated_offset;
  check(!gate.observe(changed, (kEpochUs + 2000) * 1000, 2000000), "offset step accepted");
  check(gate.state().reason == "timesync_offset_jump", "wrong offset step rejection");
}

void testDuplicateStatusAndPx4Restart() {
  auto gate = readyGate();
  check(!gate.observe(status(kEpochUs + 1000), (kEpochUs + 2000) * 1000, 2000000),
        "duplicate status accepted");
  check(gate.state().reason == "timesync_nonmonotonic_or_px4_restart", "duplicate status reason");
  gate = readyGate();
  auto reboot = status(kEpochUs + 2000);
  reboot.estimated_offset = kOffsetUs - 500000;
  reboot.observed_offset = reboot.estimated_offset;
  check(!gate.observe(reboot, (kEpochUs + 2000) * 1000, 2000000), "PX4 reboot accepted");
  check(gate.state().reason == "timesync_nonmonotonic_or_px4_restart", "PX4 reboot reason");
}

void testBootTimeDoesNotBecomeReceiveTime() {
  auto gate = readyGate();
  expectRejected([&gate] { gate.validateSample(1000000, (kEpochUs + 1000) * 1000, 1000000); },
                 "imu_wrong_time_domain");
  check(!gate.state().ready, "invalid IMU time must invalidate synchronization");
}

void testExplicitUncertaintyBudget() {
  auto gate = readyGate(1500);
  auto message = status(kEpochUs + 2000);
  message.round_trip_time = 2400;
  check(gate.observe(message, (kEpochUs + 2000) * 1000, 2000000), "configured budget ignored");
  check(gate.state().uncertainty_us == 1210.0, "configured uncertainty computation");
  message.timestamp = kEpochUs + 3000;
  message.remote_timestamp = message.timestamp;
  message.round_trip_time = 3000;
  check(!gate.observe(message, (kEpochUs + 3000) * 1000, 3000000), "budget overrun accepted");
  check(gate.state().reason == "timesync_uncertainty_exceeded", "uncertainty overrun reason");
  message.timestamp += 1000;
  message.remote_timestamp = message.timestamp;
  message.estimated_offset += 50;
  check(!gate.observe(message, (kEpochUs + 4000) * 1000, 4000000) &&
        gate.state().offset_step_us == 50 && gate.state().round_trip_time_us == 3000 &&
        gate.state().samples == 0, "strict rejection lost offset diagnostics or kept warmup");
  for (double invalid : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity()}) {
    TimeSyncConfig config;
    config.max_uncertainty_us = invalid;
    expectInvalidArgument([&config] { TimeSyncGate rejected(config); });
  }
  TimeSyncConfig config;
  config.min_samples = 0;
  expectInvalidArgument([&config] { TimeSyncGate rejected(config); });
  config.min_samples = 1;
  config.policy = "permissive";
  expectInvalidArgument([&config] { TimeSyncGate rejected(config); });
}

void testCalibrationQualityAndRecovery() {
  TimeSyncConfig config;
  config.policy = "calibration";
  config.min_samples = 2;
  TimeSyncGate gate(config);
  const auto segment = gate.state().segment;
  auto feed = [&](int64_t dt_us, uint32_t rtt) {
    auto packet = status(kEpochUs + dt_us);
    packet.round_trip_time = rtt;
    return gate.observe(packet, (kEpochUs + dt_us) * 1000, dt_us * 1000);
  };
  check(!feed(0, 6000), "domain warmup bypassed");
  check(feed(10000, 6000) && !gate.state().ready, "capture must not imply strict quality");
  check(feed(20000, 10000) && gate.state().segment == segment, "high RTT broke capture");
  check(gate.state().over_budget_count == 3 && gate.state().high_rtt_count == 1,
        "wrong quality counters");
  check(feed(30000, 400) && !gate.state().ready, "premature quality recovery");
  check(feed(40000, 400) && gate.state().ready, "strict quality did not recover");
  const int64_t now = (kEpochUs + 40000) * 1000;
  const auto ahead = now + 2000000;
  check(gate.validateSample(ahead, now, 40000000) == ahead && !gate.state().ready &&
        gate.state().publish_allowed && gate.state().future_sample_count == 1,
        "calibration must preserve the lead and withdraw strict readiness");
  expectRejected([&] { gate.validateSample(now + 11000000, now, 40000000); }, "wrong_time_domain");
  check(!gate.state().publish_allowed && gate.state().segment > segment, "unbounded future stamp");
  auto strict = readyGate();
  expectRejected([&] { strict.validateSample(ahead, now, 40000000); }, "wrong_time_domain");
}

void testCalibrationStillRejectsBrokenClocks() {
  TimeSyncConfig config;
  config.policy = "calibration";
  config.min_samples = 1;
  config.calibration_max_holdover_s = 1.5;
  TimeSyncGate gate(config);
  const auto epoch = kEpochUs * 1000;
  check(gate.observe(status(), epoch, 0), "initial DDS observation rejected");
  auto high = status(kEpochUs + 1000000);
  high.round_trip_time = 15000;
  check(gate.observe(high, epoch + 1000000000, 1000000000), "transient high RTT rejected");
  check(!gate.tick(epoch + 1600000000, 1600000000) &&
        gate.state().reason == "timesync_filter_stale", "high RTT kept filter alive");
  check(!gate.observe(high, epoch + 1600000000, 1600000000), "stale status accepted");
  check(!gate.observe(status(kEpochUs + 2600000), epoch + 2600000000, 1600000001) &&
        gate.state().reason == "host_clock_jump", "clock step immediately rearmed the gate");

  using Mutation = std::function<void(TimesyncStatus &)>;
  for (const auto &mutate : std::vector<Mutation>{
      [](auto &m) { m.source_protocol = TimesyncStatus::SOURCE_PROTOCOL_MAVLINK; },
      [](auto &m) { m.remote_timestamp = kEpochUs; },
      [](auto &m) { m.estimated_offset = 0; },
      [](auto &m) { m.estimated_offset += 2000; },
      [](auto &m) { m.estimated_offset -= 500000; },
      [](auto &m) { m.observed_offset += 100000; }}) {
    TimeSyncGate candidate(config);
    check(candidate.observe(status(), epoch, 0), "missing initial sync");
    auto packet = status(kEpochUs + 5000);
    packet.round_trip_time = 12000;
    mutate(packet);
    check(!candidate.observe(packet, epoch + 5000000, 5000000) &&
          !candidate.state().publish_allowed, "quality warning masked hard failure");
  }
}

void testMidpointKeepsNanosecondPrecision() {
  auto message = sensor();
  message.gyro_integral_dt = 5001;
  message.accelerometer_integral_dt = 5001;
  const int64_t midpoint_ns = kEpochUs * 1000 - 2500500;
  check(ImuAssembler::gyroMidpointNs(message) == midpoint_ns, "odd interval midpoint rounded");
  const auto samples = ImuAssembler().add(message);
  check(samples.size() == 1 && samples[0].timestamp_ns == midpoint_ns, "integration midpoint");
  checkVector(samples[0].angular_velocity, {1, -2, -3});
  checkVector(samples[0].linear_acceleration, {4, -5, 9.81});
}

void testAccelerationInterpolationWithoutExtrapolation() {
  ImuAssembler assembler;
  auto message = sensor();
  message.accelerometer_timestamp_relative = -1000;
  message.accelerometer_m_s2 = {0, 0, 0};
  check(assembler.add(message).empty(), "must wait for a future acceleration bracket");
  message.timestamp = kEpochUs + 5000;
  message.accelerometer_m_s2 = {10, 20, 30};
  const auto samples = assembler.add(message);
  check(samples.size() == 1 && samples[0].timestamp_ns == kEpochUs * 1000 - 2500000,
        "interpolation target");
  checkVector(samples[0].linear_acceleration, {2, -4, -6});
  check(samples[0].interpolation_span_ns == 5000000, "interpolation span");
}

void testUnusableMeasurementsRejected() {
  using Mutation = std::function<void(SensorCombined &)>;
  const std::vector<std::pair<Mutation, std::string>> cases{
    {[](auto &message) { message.accelerometer_timestamp_relative = SensorCombined::RELATIVE_TIMESTAMP_INVALID; },
      "relative_timestamp_invalid"},
    {[](auto &message) { message.gyro_clipping = 1; }, "imu_clipping"},
    {[](auto &message) { message.accelerometer_clipping = 1; }, "imu_clipping"},
    {[](auto &message) { message.gyro_integral_dt = 0; }, "invalid_integration_interval"},
    {[](auto &message) { message.accelerometer_integral_dt = 0; }, "invalid_integration_interval"},
    {[](auto &message) { message.gyro_integral_dt = 200000; }, "integration_interval_too_long"},
    {[](auto &message) { message.accelerometer_timestamp_relative = -30000; }, "sensor_skew_exceeded"},
    {[](auto &message) { message.accelerometer_m_s2[2] = std::numeric_limits<float>::infinity(); }, "nonfinite"},
    {[](auto &message) { message.timestamp = 0; }, "nonpositive_sample_time"},
    {[](auto &message) { message.timestamp = std::numeric_limits<uint64_t>::max(); }, "timestamp_out_of_range"},
  };
  for (const auto &entry : cases) {
    auto message = sensor();
    entry.first(message);
    expectRejected([&message] { ImuAssembler().add(message); }, entry.second);
  }
}

void testContinuityBreakClearsInterpolation() {
  using Mutation = std::function<void(SensorCombined &)>;
  const std::vector<std::pair<Mutation, std::string>> cases{
    {[](auto &message) { message.timestamp = kEpochUs + 101000; }, "imu_sample_gap"},
    {[](auto &message) { message.timestamp = kEpochUs; }, "imu_timestamp_nonmonotonic"},
    {[](auto &message) { message.timestamp = kEpochUs - 1; message.gyro_integral_dt = 4000; },
      "imu_timestamp_nonmonotonic"},
    {[](auto &message) { message.gyro_calibration_count = 1; }, "imu_calibration_changed"},
  };
  for (const auto &entry : cases) {
    ImuAssembler assembler;
    assembler.add(sensor());
    auto message = sensor(kEpochUs + 5000);
    entry.first(message);
    expectRejected([&assembler, &message] { assembler.add(message); }, entry.second);
    check(assembler.pendingGyros() == 0 && assembler.pendingAccels() == 0,
          "continuity break retained interpolation history");
    check(assembler.add(sensor()).size() == 1, "continuity break retained last timestamp");
  }
}

void testResetAndLongBracketCannotInterpolate() {
  ImuAssembler assembler(0.01);
  auto message = sensor();
  message.accelerometer_timestamp_relative = -1000;
  assembler.add(message);
  assembler.reset();
  message.timestamp = kEpochUs + 5000;
  check(assembler.add(message).empty() && assembler.pendingGyros() == 1,
        "interpolation crossed an explicit reset");
  message.timestamp = kEpochUs + 20000;
  check(assembler.add(message).empty(), "interpolation crossed a missing acceleration bracket");
  check(assembler.droppedUnbracketed() == 1, "long bracket must count dropped gyro");
}

void testAccelerationAheadDropsOnlyFirstGyro() {
  ImuAssembler assembler;
  auto message = sensor();
  message.accelerometer_timestamp_relative = 1000;
  check(assembler.add(message).empty(), "acceleration must not extrapolate backwards");
  message.timestamp = kEpochUs + 5000;
  check(assembler.add(message).size() == 1, "next bracketed gyro lost");
  check(assembler.droppedUnbracketed() == 1, "wrong unbracketed count");
}

}  // namespace

int main() {
  const std::vector<std::pair<std::string, std::function<void()>>> tests{
    {"FRD/FLU and covariance", testFrameAndCovariance},
    {"agent time identity", testAgentTimeIsNotOffsetTwice},
    {"invalid synchronization", testInvalidTimeSyncFailsClosed},
    {"missing and timed-out synchronization", testMissingSyncAndTimeout},
    {"host clock and offset discontinuities", testClockAndOffsetDiscontinuities},
    {"duplicate synchronization and PX4 restart", testDuplicateStatusAndPx4Restart},
    {"boot time rejection", testBootTimeDoesNotBecomeReceiveTime},
    {"explicit uncertainty budget", testExplicitUncertaintyBudget},
    {"calibration quality and recovery", testCalibrationQualityAndRecovery},
    {"calibration clock failures", testCalibrationStillRejectsBrokenClocks},
    {"nanosecond integration midpoint", testMidpointKeepsNanosecondPrecision},
    {"acceleration interpolation", testAccelerationInterpolationWithoutExtrapolation},
    {"unusable measurement rejection", testUnusableMeasurementsRejected},
    {"continuity reset", testContinuityBreakClearsInterpolation},
    {"reset and missing brackets", testResetAndLongBracketCannotInterpolate},
    {"acceleration ahead", testAccelerationAheadDropsOnlyFirstGyro},
  };
  for (const auto &entry : tests) {
    try {
      entry.second();
    } catch (const std::exception &error) {
      std::cerr << entry.first << ": " << error.what() << '\n';
      return 1;
    }
  }
  std::cout << tests.size() << " conversion regression scenarios passed\n";
  return 0;
}
