"""Select one airborne task before manual Offboard entry. No mode or arm commands."""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from drone_bringup.navigation import navigation_nodes
from drone_bringup.vehicle import vehicle_argument, vehicle_ns


def start_task(context):
    task = LaunchConfiguration("task").perform(context)
    if task not in ("hover", "mission"):
        raise RuntimeError(f"Unknown Offboard task: {task}")
    domain = int(os.environ.get("ROS_DOMAIN_ID", "0"))
    if domain <= 0 or domain == 93:
        raise RuntimeError("Use the same nonzero ROS domain as PX4 and OpenVINS, excluding reserved domain 93.")
    uav_id = int(LaunchConfiguration("uav_id").perform(context))
    ns = vehicle_ns(uav_id)
    actions = []
    if task == "mission":
        actions.extend(navigation_nodes(
            uav_id=uav_id,
            rviz=LaunchConfiguration("rviz").perform(context) == "true",
            mapping_params=LaunchConfiguration("mapping_params").perform(context)))
    actions.append(Node(
        package="drone_control", executable="offboard", namespace=ns, output="screen",
        parameters=[{"task": task, "uav_id": uav_id,
                     "fused": LaunchConfiguration("fused").perform(context) == "true"}],
        remappings=[(f"vio/{topic}", f"{ns}/ov_msckf/{topic}")
                    for topic in ("poseimu", "points_msckf", "points_slam")],
        on_exit=Shutdown(reason="Offboard task exited"),
    ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        vehicle_argument(),
        DeclareLaunchArgument("task", default_value="hover", choices=["hover", "mission"],
                              description="Mission waits for a fresh odom goal after manual takeover. "
                                          "After interruption, hold and wait for a new selection."),
        DeclareLaunchArgument("fused", default_value="false", choices=["true", "false"],
                              description="Require EKF2 vision XY+Z for hover. Always required for mission."),
        DeclareLaunchArgument("rviz", default_value="false", choices=["true", "false"],
                              description="Open the mission map and goal tool on this computer."),
        DeclareLaunchArgument("mapping_params", default_value="",
                              description="Optional ROS params for measured depth scale and confirmed free space."),
        OpaqueFunction(function=start_task),
    ])
