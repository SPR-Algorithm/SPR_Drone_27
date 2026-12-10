"""Run stereo OpenVINS on the D435i infrared cameras and its internal IMU."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([
        FindPackageShare("drone_bringup"), "config", "estimator_config.yaml",
    ])
    return LaunchDescription([
        DeclareLaunchArgument(
            "start_camera", default_value="true", choices=["true", "false"],
            description="Start the D435i driver. Set false for an existing driver or a bag.",
        ),
        DeclareLaunchArgument(
            "config_path", default_value=config,
            description="OpenVINS estimator YAML with matching camera and IMU calibration files.",
        ),
        DeclareLaunchArgument(
            "rviz", default_value="false", choices=["true", "false"],
            description="Open RViz2 with the stereo VIO displays.",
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
                "enable_gyro": True, "enable_accel": True,
                "gyro_fps": 200, "accel_fps": 63,
                # Interpolate acceleration to each gyro sample timestamp.
                "unite_imu_method": 2,
            }],
            on_exit=Shutdown(reason="RealSense driver exited"),
        ),
        Node(
            package="ov_msckf", executable="run_subscribe_msckf",
            namespace="ov_msckf", output="screen",
            parameters=[{"config_path": LaunchConfiguration("config_path")}],
            on_exit=Shutdown(reason="OpenVINS exited"),
        ),
        Node(
            package="rviz2", executable="rviz2", name="rviz2",
            condition=IfCondition(LaunchConfiguration("rviz")),
            arguments=["-d", PathJoinSubstitution([
                FindPackageShare("drone_bringup"), "config", "vio.rviz",
            ])],
        ),
    ])
