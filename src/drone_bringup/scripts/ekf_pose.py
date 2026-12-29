#!/usr/bin/python3
"""Read PX4 EKF2 odometry for live mapping. Publish ROS pose and TF only."""

import math
import time

from geometry_msgs.msg import PoseStamped, Quaternion, TransformStamped
from px4_msgs.msg import EstimatorStatusFlags, TimesyncStatus, VehicleOdometry
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


def enu_flu(q):
    """Hamilton FRD-to-NED (wxyz) to FLU-to-ENU: Rz(pi/2) Rx(pi) R Rx(pi)."""
    w, x, y, z = (float(v) for v in q)
    k = math.sqrt(0.5) / math.hypot(w, x, y, z)
    return Quaternion(x=k * (x + y), y=k * (x - y), z=k * (w - z), w=k * (w + z))


class EkfPose(Node):
    """Keep one continuous EKF2 origin per map. A reset requires a fresh map."""

    def __init__(self):
        super().__init__("ekf_pose")
        self.odom_frame = self.declare_parameter("odom_frame", "odom").value
        self.last_sync = self.last_aiding = 0.0
        self.reset_counter = None
        self.last_us = 0
        self.stopped = False
        self.pose_pub = self.create_publisher(PoseStamped, "spr/pose", qos_profile_sensor_data)
        self.tf = TransformBroadcaster(self)
        mount = self.declare_parameter("camera_mount", Parameter.Type.DOUBLE_ARRAY).value
        if mount:
            self.publish_mount(mount)
        inputs = [
            ("vehicle_odometry", VehicleOdometry, self.on_odometry),
            ("estimator_status_flags", EstimatorStatusFlags, self.on_flags),
            ("timesync_status", TimesyncStatus, self.on_sync),
        ]
        for name, kind, callback in inputs:
            version = getattr(kind, "MESSAGE_VERSION", 0)
            topic = "fmu/out/" + name + (f"_v{version}" if version else "")
            self.create_subscription(kind, topic, callback, qos_profile_sensor_data)

    def publish_mount(self, mount):
        """Measured T_base_link_camera_link, metres and Hamilton xyzw. Driver supplies optical TF."""
        if (len(mount) != 7 or not all(math.isfinite(v) for v in mount)
                or abs(math.hypot(*mount[3:]) - 1) > 1e-4):
            raise ValueError("camera_mount requires XYZ metres and a unit xyzw quaternion")
        tf = TransformStamped(child_frame_id="camera_link")
        tf.header.frame_id = "base_link"
        tf.header.stamp = self.get_clock().now().to_msg()
        t = tf.transform.translation
        t.x, t.y, t.z = mount[:3]
        tf.transform.rotation = Quaternion(x=mount[3], y=mount[4], z=mount[5], w=mount[6])
        self.mount_tf = StaticTransformBroadcaster(self)
        self.mount_tf.sendTransform(tf)

    def on_sync(self, msg):
        if msg.source_protocol == msg.SOURCE_PROTOCOL_DDS and msg.estimated_offset < 0:
            self.last_sync = time.monotonic()

    def on_flags(self, msg):
        active = (msg.cs_ev_pos and msg.cs_ev_hgt and msg.cs_opt_flow
                  and (msg.cs_rng_hgt or msg.cs_rng_terrain) and not msg.cs_rng_fault
                  and not msg.cs_rng_stuck and not msg.cs_inertial_dead_reckoning)
        self.last_aiding = time.monotonic() if active else 0.0

    def on_odometry(self, msg):
        now = time.monotonic()
        if not self.last_sync or not 0 <= now - self.last_sync <= 2.5:
            return
        if (self.stopped or not self.last_aiding or not 0 <= now - self.last_aiding <= 1.6
                or msg.pose_frame != msg.POSE_FRAME_NED
                or not all(math.isfinite(v) for v in (*msg.position, *msg.q))
                or abs(math.hypot(*msg.q) - 1) > 0.01):
            return

        # Hardware XRCE supplies host microseconds.
        sample_us = msg.timestamp_sample
        clock_us = self.get_clock().now().nanoseconds // 1000
        if self.last_us and (msg.reset_counter != self.reset_counter
                             or clock_us < self.last_us - 100000):
            self.stopped = True
            self.get_logger().error("EKF2 or clock reset, restart with an empty map")
            return
        if sample_us <= self.last_us or not -50000 <= clock_us - sample_us <= 100000:
            return
        if self.reset_counter is None:
            self.get_logger().info(f"EKF2 pose available in {self.odom_frame} (ENU)")
        self.reset_counter = msg.reset_counter
        self.last_us = sample_us
        pose = PoseStamped()
        pose.header.frame_id = self.odom_frame
        pose.header.stamp.sec, us = divmod(sample_us, 1000000)
        pose.header.stamp.nanosec = us * 1000
        p = pose.pose.position
        north, east, down = (float(v) for v in msg.position)
        p.x, p.y, p.z = east, north, -down
        pose.pose.orientation = enu_flu(msg.q)
        tf = TransformStamped(header=pose.header, child_frame_id="base_link")
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = p.x, p.y, p.z
        tf.transform.rotation = pose.pose.orientation
        self.tf.sendTransform(tf)
        self.pose_pub.publish(pose)


def main():
    rclpy.init()
    node = EkfPose()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
