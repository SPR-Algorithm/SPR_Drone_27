"""Exercise the compiled bridge through public ROS interfaces in an isolated domain.

These synthetic messages establish transport behavior, not hardware acceptance.
The probe never imports a bridge implementation or publishes flight commands.
"""

import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import pytest


pytestmark = pytest.mark.skipif(
    os.environ.get('SPR_ALLOW_SYNTHETIC_ROS_TESTS') != '1',
    reason='synthetic ROS publishers require explicit opt-in; never use for hardware acceptance',
)

rclpy = pytest.importorskip('rclpy')
px4_messages = pytest.importorskip('px4_msgs.msg')
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import QoSProfile, ReliabilityPolicy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from sensor_msgs.msg import Imu


def bridge_executable():
    configured = os.environ.get('SPR_PX4_BRIDGE_EXECUTABLE')
    if configured:
        executable = Path(configured)
    else:
        from ament_index_python.packages import get_package_prefix
        executable = Path(get_package_prefix('px4_bridge')) / 'lib/px4_bridge/px4_bridge'
    assert executable.is_file() and os.access(executable, os.X_OK), (
        f'compiled bridge not executable: {executable}; build px4_bridge or set '
        'SPR_PX4_BRIDGE_EXECUTABLE'
    )
    return str(executable.resolve())


def diagnostic_values(message):
    status = message.status[0]
    return status, {item.key: item.value for item in status.values}


def is_true(value):
    return value.lower() == 'true'


def spin_until(executor, predicate, timeout=3.0, pump=None):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if pump is not None:
            pump()
        executor.spin_once(timeout_sec=0.01)
        if predicate():
            return True
    return False


class BridgeProbe:
    """Subprocess plus a rclpy publisher/subscriber probe; no bridge private APIs."""

    def __init__(self, executable, domain_id):
        self.context = Context()
        rclpy.init(args=[], context=self.context, domain_id=domain_id)
        self.node = Node('bridge_transport_probe', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        suffix = f'/spr_bridge_test_{os.getpid()}_{time.monotonic_ns()}'
        self.node_name = f'px4_bridge_test_{time.monotonic_ns()}'
        self.topic_map = {
            'sensor_topic': suffix + '/input',
            'timesync_topic': suffix + '/time',
            'imu_topic': suffix + '/imu',
            'diagnostics_topic': suffix + '/diagnostics',
        }
        self.offset_us = 10_000_000 - time.time_ns() // 1000
        qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sensor_publisher = self.node.create_publisher(
            px4_messages.SensorCombined, self.topic_map['sensor_topic'], qos)
        self.sync_publisher = self.node.create_publisher(
            px4_messages.TimesyncStatus, self.topic_map['timesync_topic'], qos)
        self.samples = []
        self.diagnostics = []
        self.sample_subscription = self.node.create_subscription(
            Imu, self.topic_map['imu_topic'], self.samples.append, qos)
        self.diagnostic_subscription = self.node.create_subscription(
            DiagnosticArray, self.topic_map['diagnostics_topic'], self.diagnostics.append, qos)
        self.parameters = AsyncParameterClient(self.node, '/' + self.node_name)
        command = [executable, '--ros-args', '-r', '__node:=' + self.node_name]
        for name, value in self.topic_map.items():
            command.extend(['-p', f'{name}:={value}'])
        # Only this isolated test process uses these limits. The production
        # defaults remain unchanged; 1 Hz diagnostics fit inside the test gap.
        command.extend([
            '-p', 'max_gap_s:=1.5',
            '-p', 'min_rate_hz:=1.0',
        ])
        environment = dict(os.environ, ROS_DOMAIN_ID=str(domain_id), ROS_LOCALHOST_ONLY='1')
        self.log = tempfile.TemporaryFile(mode='w+t')
        self.process = subprocess.Popen(
            command, env=environment, stdout=self.log, stderr=subprocess.STDOUT)

    def log_text(self):
        self.log.seek(0)
        return self.log.read()

    def ready(self):
        def discovered():
            return (
                self.sensor_publisher.get_subscription_count() > 0 and
                self.sync_publisher.get_subscription_count() > 0 and
                self.sample_subscription.get_publisher_count() > 0 and
                self.diagnostic_subscription.get_publisher_count() > 0 and
                self.parameters.services_are_ready()
            )
        assert spin_until(self.executor, discovered, timeout=5.0), self.log_text()
        # ROS graph discovery may precede a best-effort DDS writer matching
        # its remote reader. Wait for a normal heartbeat before one-shot input.
        assert spin_until(self.executor, lambda: bool(self.diagnostics)), self.log_text()
        assert self.process.poll() is None, self.log_text()

    def spin_for(self, duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.01)

    def wait_diagnostic(self, predicate, *, after=0, timeout=3.0, pump=None):
        found = []

        def matching():
            for message in reversed(self.diagnostics[after:]):
                status, values = diagnostic_values(message)
                if predicate(status, values):
                    found[:] = [status, values]
                    return True
            return False

        assert spin_until(self.executor, matching, timeout=timeout, pump=pump), (
            'expected diagnostic not received; latest=' +
            repr(diagnostic_values(self.diagnostics[-1]) if self.diagnostics else None) +
            '\n' + self.log_text())
        return found

    def publish_sync(self, *, protocol=2, rtt=200, residual_us=0):
        stamp_us = time.time_ns() // 1000
        message = px4_messages.TimesyncStatus()
        message.timestamp = stamp_us
        message.remote_timestamp = stamp_us
        message.estimated_offset = self.offset_us
        message.observed_offset = self.offset_us + residual_us
        message.round_trip_time = rtt
        message.source_protocol = protocol
        self.sync_publisher.publish(message)
        self.spin_for(0.04)

    def converge(self):
        mark = len(self.diagnostics)
        self.publish_sync()
        self.publish_sync()
        return self.wait_diagnostic(
            lambda _, values: is_true(values['sync_ready']), after=mark)

    def publish_sensor(self, stamp_us=None, **changes):
        message = px4_messages.SensorCombined()
        message.timestamp = time.time_ns() // 1000 if stamp_us is None else stamp_us
        message.gyro_rad = [1.0, 2.0, 3.0]
        message.gyro_integral_dt = 5000
        message.accelerometer_integral_dt = 5000
        message.accelerometer_m_s2 = [0.0, 0.0, -9.81]
        for name, value in changes.items():
            setattr(message, name, value)
        self.sensor_publisher.publish(message)
        return message.timestamp

    def wait_samples(self, count):
        assert spin_until(self.executor, lambda: len(self.samples) >= count), self.log_text()
        assert len(self.samples) == count

    def close(self):
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            try:
                self.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                self.process.terminate()
                try:
                    self.process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait(timeout=2)
        self.executor.remove_node(self.node)
        self.node.destroy_node()
        self.executor.shutdown()
        self.context.shutdown()
        self.log.close()


@pytest.fixture
def ros_pair(monkeypatch):
    # Use a non-default domain and exclusively private topics. Localhost-only
    # discovery also prevents these synthetic messages from reaching devices.
    domain_id = 180 + os.getpid() % 40
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    probe = BridgeProbe(bridge_executable(), domain_id)
    try:
        probe.ready()
        yield probe
    finally:
        probe.close()


def test_real_messages_transport_and_fails_closed_after_bad_sync(ros_pair):
    probe = ros_pair
    probe.publish_sensor()
    status, values = probe.wait_diagnostic(
        lambda _, values: int(values['received_count']) == 1)
    assert status.level == DiagnosticStatus.ERROR
    assert int(values['output_count']) == 0
    assert probe.samples == []

    probe.converge()
    stamp_us = probe.publish_sensor()
    probe.wait_samples(1)
    result = probe.samples[0]
    assert result.header.frame_id == 'imu_link'
    assert result.header.stamp.sec * 1_000_000_000 + result.header.stamp.nanosec == stamp_us * 1000 - 2_500_000
    assert result.angular_velocity.x == 1.0
    assert result.angular_velocity.y == -2.0
    assert result.angular_velocity.z == -3.0
    assert result.linear_acceleration.z == pytest.approx(9.81, abs=1e-5)
    assert result.orientation_covariance[0] == -1.0
    assert list(result.angular_velocity_covariance) == [0.0] * 9
    assert list(result.linear_acceleration_covariance) == [0.0] * 9
    _, values = probe.wait_diagnostic(
        lambda _, values: int(values['received_count']) == 2 and int(values['output_count']) == 1)
    assert int(values['last_input_timestamp_us']) == stamp_us
    assert 'input_rate_hz' in values

    mark = len(probe.diagnostics)
    probe.publish_sync(protocol=1)
    probe.wait_diagnostic(
        lambda status, values: status.level == DiagnosticStatus.ERROR and
        not is_true(values['sync_ready']) and values['event_type'] == 'timesync_not_dds',
        after=mark)
    probe.publish_sensor()
    _, values = probe.wait_diagnostic(
        lambda _, values: int(values['received_count']) == 3)
    assert int(values['output_count']) == 1
    assert probe.samples == [result]


def test_high_rtt_warns_without_flushing_and_stops_on_rollback(ros_pair):
    probe = ros_pair
    probe.publish_sync(rtt=6000)
    probe.publish_sync(rtt=6000)
    _, initial = probe.wait_diagnostic(lambda _, v: is_true(v['publish_allowed']))
    assert initial['sync_state'] == 'dds_time_valid'
    assert 'sync_policy' not in initial and 'sync_budget_us' not in initial
    # Keep the pending gyro across the high-RTT observation.
    stamp = probe.publish_sensor(accelerometer_timestamp_relative=-1000)
    probe.publish_sync(rtt=14000)
    probe.publish_sensor(stamp + 5000, accelerometer_timestamp_relative=-1000)
    probe.wait_samples(1)
    status, values = probe.wait_diagnostic(lambda _, v: int(v['output_count']) == 1)
    assert status.level == DiagnosticStatus.WARN and status.message == 'timesync_high_rtt'
    assert is_true(values['publish_allowed']) and is_true(values['high_rtt'])
    assert not is_true(values['sync_ready']) and values['sync_state'] == status.message
    assert values['segment_id'] == initial['segment_id']
    assert int(values['high_rtt_count']) == 1 and float(values['sync_uncertainty_us']) == 7000
    assert int(values['pending_gyros']) == 1 and int(values['dropped_count']) == 0
    # A fresh pair avoids testing the arrival-age limit instead of rollback.
    stamp = probe.publish_sensor(accelerometer_timestamp_relative=-1000)
    probe.publish_sensor(stamp)
    status, values = probe.wait_diagnostic(lambda _, v: int(v['received_count']) == 4)
    assert status.level == DiagnosticStatus.ERROR and not is_true(values['publish_allowed'])
    assert int(values['timestamp_anomaly_count']) == 1
    assert int(values['dropped_count']) + int(values['output_count']) == 4
    assert int(values['dropped_pending_on_reset']) == 1
    assert int(values['dropped_imu_timestamp_nonmonotonic']) == 1
    assert int(values['pending_gyros']) == 0


def test_residual_warning_does_not_stop_valid_imu(ros_pair):
    probe = ros_pair
    probe.publish_sync(rtt=3123, residual_us=15000)
    probe.publish_sync(rtt=6000, residual_us=-15000)
    probe.wait_diagnostic(lambda _, values: is_true(values['publish_allowed']))
    stamp_us = probe.publish_sensor()
    probe.wait_samples(1)
    status, values = probe.wait_diagnostic(lambda _, v: int(v['output_count']) == 1)
    assert status.level == DiagnosticStatus.WARN and status.message == 'timesync_offset_residual'
    assert not is_true(values['sync_ready']) and is_true(values['publish_allowed'])
    assert int(values['offset_residual_us']) == -15000
    assert float(values['sync_uncertainty_us']) == 18000
    assert int(values['last_sample_ns']) == stamp_us * 1000 - 2_500_000
    assert int(values['dropped_count']) == 0


def test_real_messages_reconnection_requires_new_time_segment(ros_pair):
    probe = ros_pair
    _, values = probe.converge()
    segment = int(values['segment_id'])
    probe.publish_sensor()
    probe.wait_samples(1)
    _, values = probe.wait_diagnostic(
        lambda _, values: values['event_type'] == 'imu_link_timeout', timeout=2.5)
    assert int(values['segment_id']) > segment
    assert not is_true(values['sync_ready'])

    probe.publish_sync()
    probe.publish_sensor()
    _, values = probe.wait_diagnostic(
        lambda _, values: int(values['received_count']) == 2)
    assert not is_true(values['sync_ready'])
    assert int(values['output_count']) == 1
    assert len(probe.samples) == 1
    mark = len(probe.diagnostics)
    probe.publish_sync()
    probe.wait_diagnostic(lambda _, values: is_true(values['sync_ready']), after=mark)
    probe.publish_sensor()
    probe.wait_samples(2)


def test_invalid_input_never_reports_a_healthy_output_and_can_recover(ros_pair):
    probe = ros_pair
    probe.converge()
    probe.publish_sensor(gyro_clipping=1)
    status, values = probe.wait_diagnostic(
        lambda _, values: int(values['received_count']) == 1)
    assert status.level == DiagnosticStatus.ERROR
    assert status.message == 'waiting_for_valid_imu'
    assert int(values['output_count']) == 0
    assert int(values['dropped_imu_clipping']) == 1
    assert probe.samples == []

    probe.publish_sensor()
    probe.wait_samples(1)
    status, values = probe.wait_diagnostic(
        lambda _, values: int(values['received_count']) == 2)
    assert status.level != DiagnosticStatus.ERROR
    assert int(values['output_count']) == 1
    assert int(values['dropped_imu_clipping']) == 1


def test_invalid_continuous_input_ends_segment_after_output_timeout(ros_pair):
    probe = ros_pair
    _, values = probe.converge()
    segment = int(values['segment_id'])
    probe.publish_sensor()
    probe.wait_samples(1)
    mark = len(probe.diagnostics)
    next_input = time.monotonic()
    next_sync = time.monotonic() + 0.3

    def keep_invalid_stream_live():
        nonlocal next_input, next_sync
        now = time.monotonic()
        if now >= next_input:
            probe.publish_sensor(gyro_clipping=1)
            next_input = now + 0.02
        if now >= next_sync:
            probe.publish_sync()
            next_sync = now + 0.3

    status, values = probe.wait_diagnostic(
        lambda _, values: values['event_type'] == 'imu_output_timeout',
        after=mark, timeout=2.5, pump=keep_invalid_stream_live)
    assert status.level == DiagnosticStatus.ERROR
    assert int(values['segment_id']) > segment
    assert not is_true(values['sync_ready'])
    assert int(values['dropped_imu_clipping']) > 1
    assert len(probe.samples) == 1
    probe.converge()
    probe.publish_sensor()
    probe.wait_samples(2)


def test_continuity_parameters_cannot_change_during_a_run(ros_pair):
    probe = ros_pair
    for name, value in [('max_gap_s', 0.2), ('sensor_topic', '/unused'),
                        ('sync_min_samples', 5), ('sync_max_holdover_s', 3.0),
                        ('use_sim_time', True)]:
        future = probe.parameters.set_parameters([Parameter(name, value=value)])
        assert spin_until(probe.executor, future.done)
        result = future.result().results[0]
        assert not result.successful
        assert 'restart' in result.reason
    future = probe.parameters.get_parameters(['max_gap_s', 'use_sim_time'])
    assert spin_until(probe.executor, future.done)
    values = future.result().values
    assert values[0].double_value == 1.5
    assert not values[1].bool_value


def test_reject_sim_clock_until_agent_sim_time_mapping_exists(monkeypatch):
    domain_id = 180 + os.getpid() % 40
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    environment = dict(os.environ, ROS_DOMAIN_ID=str(domain_id), ROS_LOCALHOST_ONLY='1')
    suffix = f'/spr_bridge_reject_sim_{time.monotonic_ns()}'
    command = [bridge_executable(), '--ros-args', '-p', 'use_sim_time:=true']
    for name in ['sensor_topic', 'timesync_topic', 'imu_topic', 'diagnostics_topic']:
        command.extend(['-p', f'{name}:={suffix}/{name}'])
    result = subprocess.run(
        command,
        env=environment, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, timeout=5, check=False)
    assert result.returncode != 0
    assert 'use_sim_time=false' in result.stdout
