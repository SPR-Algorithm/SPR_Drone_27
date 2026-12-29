"""Run OpenVINS with the D435i stereo pair and PX4 IMU on /spr/imu."""
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription,
    LogInfo, OpaqueFunction, Shutdown,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace, SetRemap
from drone_bringup.vehicle import node_params, tf_topics, vehicle_argument, vehicle_ns
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup = FindPackageShare("drone_bringup")
    start_bridge = LaunchConfiguration("start_px4_bridge")
    config = PathJoinSubstitution([bringup, "config", "vio-d435i-px4-2026-12-23.yaml"])

    return LaunchDescription([
        vehicle_argument(),
        DeclareLaunchArgument(
            "start_camera", default_value="true", choices=["true", "false"],
            description="Start the 848x480, 30 Hz D435i stereo driver.",
        ),
        DeclareLaunchArgument(
            "publish_vision", default_value="false", choices=["true", "false"],
            description="Explicitly supply live PX4-IMU OpenVINS to EKF2. Never use during bag replay.",
        ),
        DeclareLaunchArgument(
            "depth", default_value="false", choices=["true", "false"],
            description="Also publish rectified 848x480 depth and intrinsics for navigation.",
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
        OpaqueFunction(function=start_sensors),
    ])


def start_sensors(context):
    uav_id = int(LaunchConfiguration("uav_id").perform(context))
    ns = vehicle_ns(uav_id)
    bringup = FindPackageShare("drone_bringup")
    start_bridge = LaunchConfiguration("start_px4_bridge")
    bridge_config = PathJoinSubstitution([FindPackageShare("px4_bridge"), "config", "px4.yaml"])
    imu = ns + "/spr/imu"
    # Reuse the estimator and RViz without starting the 60 Hz internal-IMU driver.
    vio = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([bringup, "launch", "vio.launch.py"])),
        launch_arguments={
            "start_camera": "false",
            "config_path": LaunchConfiguration("config_path"),
            "rviz": LaunchConfiguration("rviz"),
        }.items(),
    )

    if ns:
        # OpenVINS reads absolute inputs from the existing calibration YAML.
        names = ["/spr/imu", "/camera/camera/infra1/image_rect_raw",
                 "/camera/camera/infra2/image_rect_raw", "/ov_msckf/odomimu",
                 "/ov_msckf/pathimu", "/ov_msckf/points_msckf", "/ov_msckf/trackhist"]
        vio = GroupAction(actions=[
            PushRosNamespace(ns),
            *[SetRemap(src=a, dst=b) for a, b in tf_topics(ns) + [(n, ns + n) for n in names]],
            vio,
        ])

    def after_first_imu(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return [Shutdown(reason="Failed to wait for /spr/imu")]
        return [vio]

    return [
        ExecuteProcess(
            cmd=["MicroXRCEAgent", "serial", "--dev", LaunchConfiguration("serial_port"),
                 "-b", LaunchConfiguration("baud_rate")],
            condition=IfCondition(LaunchConfiguration("start_agent")), output="screen",
            on_exit=Shutdown(reason="Micro XRCE-DDS Agent exited"),
        ),
        Node(
            package="px4_bridge", executable="px4_bridge", namespace=ns, output="screen",
            condition=IfCondition(start_bridge),
            parameters=[node_params(bridge_config.perform(context), "px4_bridge", ns)],
            remappings=[(name, ns + name) for name in (
                "/spr/imu", "/spr/diagnostics", "/fmu/out/sensor_combined",
                "/fmu/out/timesync_status")] if ns else [],
            on_exit=Shutdown(reason="PX4 IMU bridge exited"),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([bringup, "launch", "d435i.launch.py"])),
            condition=IfCondition(LaunchConfiguration("start_camera")),
            launch_arguments={"uav_id": str(uav_id), "depth": LaunchConfiguration("depth")}.items(),
        ),
        Node(
            package="drone_control", executable="vision_input", namespace=ns, output="screen",
            condition=IfCondition(LaunchConfiguration("publish_vision")),
            parameters=[{"publish_vision": True, "uav_id": uav_id}],
            remappings=[(f"vio/{topic}", f"{ns}/ov_msckf/{topic}")
                        for topic in ("poseimu", "points_msckf", "points_slam")],
        ),
        # OpenVINS drains its stereo queue from the IMU callback. Avoid buffering
        # images during DDS startup. For replay, subscribe before playback begins.
        LogInfo(condition=IfCondition(start_bridge), msg=f"Waiting for {imu} before starting OpenVINS"),
        ExecuteProcess(
            cmd=["ros2", "topic", "echo", imu, "sensor_msgs/msg/Imu", "--once",
                 "--field", "header.stamp", "--qos-reliability", "best_effort", "--no-daemon"],
            condition=IfCondition(start_bridge), on_exit=after_first_imu,
        ),
        GroupAction(condition=UnlessCondition(start_bridge), actions=[vio]),
    ]
