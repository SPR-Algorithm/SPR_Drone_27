"""D435i stereo and optional depth only. The PX4 VIO pipeline supplies its own IMU."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from drone_bringup.vehicle import tf_topics, vehicle_argument, vehicle_ns


def generate_launch_description():
    return LaunchDescription([
        vehicle_argument(),
        DeclareLaunchArgument(
            "depth", default_value="true", choices=["true", "false"],
            description="Publish rectified depth and intrinsics alongside stereo IR at 848x480, 30 Hz.",
        ),
        OpaqueFunction(function=start_camera),
    ])


def start_camera(context):
    ns = vehicle_ns(int(LaunchConfiguration("uav_id").perform(context)))
    return [
        Node(
            package="realsense2_camera", executable="realsense2_camera_node",
            namespace=ns + "/camera", name="camera", output="screen", remappings=tf_topics(ns),
            parameters=[{
                "enable_infra1": True, "enable_infra2": True,
                "enable_depth": LaunchConfiguration("depth"), "enable_color": False,
                "depth_module.depth_profile": "848x480x30",
                "depth_module.depth_format": "Z16",
                "depth_module.infra_profile": "848x480x30",
                "depth_module.infra1_format": "Y8", "depth_module.infra2_format": "Y8",
                "infra1_qos": "DEFAULT", "infra2_qos": "DEFAULT",
                "depth_module.emitter_enabled": 0,
                "enable_gyro": False, "enable_accel": False, "unite_imu_method": 0,
            }],
            on_exit=Shutdown(reason="RealSense driver exited"),
        ),
    ]
