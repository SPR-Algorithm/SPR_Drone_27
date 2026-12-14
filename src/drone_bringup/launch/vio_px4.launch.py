"""Run OpenVINS with the D435i stereo pair and PX4 IMU on /spr/imu."""
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription,
    LogInfo, Shutdown,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup = FindPackageShare("drone_bringup")
    start_bridge = LaunchConfiguration("start_px4_bridge")
    config = PathJoinSubstitution([bringup, "config", "vio-d435i-px4-2026-12-14.yaml"])
    bridge_config = PathJoinSubstitution([FindPackageShare("px4_bridge"), "config", "px4.yaml"])

    # Reuse the estimator and RViz without starting the 60 Hz internal-IMU driver.
    vio = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([bringup, "launch", "vio.launch.py"])),
        launch_arguments={
            "start_camera": "false",
            "config_path": LaunchConfiguration("config_path"),
            "rviz": LaunchConfiguration("rviz"),
        }.items(),
    )

    def after_first_imu(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return [Shutdown(reason="Failed to wait for /spr/imu")]
        return [vio]

    return LaunchDescription([
        DeclareLaunchArgument(
            "start_camera", default_value="true", choices=["true", "false"],
            description="Start the 848x480, 30 Hz D435i stereo driver.",
        ),
        DeclareLaunchArgument(
            "start_px4_bridge", default_value="true", choices=["true", "false"],
            description="Set false for an existing /spr/imu publisher or a recorded bag.",
        ),
        DeclareLaunchArgument(
            "start_agent", default_value=start_bridge, choices=["true", "false"],
            description="Start MicroXRCEAgent with the bridge. Set false for an existing Agent.",
        ),
        DeclareLaunchArgument(
            "serial_port", default_value="/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0",
            description="Serial device connected to PX4 TELEM2.",
        ),
        DeclareLaunchArgument("baud_rate", default_value="921600", description="TELEM2 baud rate."),
        DeclareLaunchArgument(
            "config_path", default_value=config,
            description="OpenVINS YAML for the stereo pair and /spr/imu in the FLU frame.",
        ),
        DeclareLaunchArgument(
            "rviz", default_value="false", choices=["true", "false"],
            description="Open RViz2 with the stereo VIO displays.",
        ),
        ExecuteProcess(
            cmd=["MicroXRCEAgent", "serial", "--dev", LaunchConfiguration("serial_port"),
                 "-b", LaunchConfiguration("baud_rate")],
            condition=IfCondition(LaunchConfiguration("start_agent")), output="screen",
            on_exit=Shutdown(reason="Micro XRCE-DDS Agent exited"),
        ),
        Node(
            package="px4_bridge", executable="px4_bridge", output="screen",
            condition=IfCondition(start_bridge), parameters=[bridge_config],
            on_exit=Shutdown(reason="PX4 IMU bridge exited"),
        ),
        Node(
            package="realsense2_camera", executable="realsense2_camera_node",
            namespace="camera", name="camera", output="screen",
            condition=IfCondition(LaunchConfiguration("start_camera")),
            parameters=[{
                "enable_infra1": True, "enable_infra2": True,
                "enable_depth": False, "enable_color": False,
                "depth_module.infra_profile": "848x480x30",
                "depth_module.infra1_format": "Y8", "depth_module.infra2_format": "Y8",
                "infra1_qos": "DEFAULT", "infra2_qos": "DEFAULT",
                "depth_module.emitter_enabled": 0,
                "enable_gyro": False, "enable_accel": False, "unite_imu_method": 0,
            }],
            on_exit=Shutdown(reason="RealSense driver exited"),
        ),
        # OpenVINS drains its stereo queue from the IMU callback. Avoid buffering
        # images during DDS startup. For replay, subscribe before playback begins.
        LogInfo(condition=IfCondition(start_bridge), msg="Waiting for /spr/imu before starting OpenVINS"),
        ExecuteProcess(
            cmd=["ros2", "topic", "echo", "/spr/imu", "sensor_msgs/msg/Imu", "--once",
                 "--field", "header.stamp", "--qos-reliability", "best_effort", "--no-daemon"],
            condition=IfCondition(start_bridge), on_exit=after_first_imu,
        ),
        GroupAction(condition=UnlessCondition(start_bridge), actions=[vio]),
    ])
