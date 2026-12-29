"""Live navigation with PX4 EKF2, D435i depth and EGO."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node

from .vehicle import node_params, tf_topics, vehicle_ns


def navigation_nodes(*, rviz, mapping_params=None, uav_id=0):
    """Live EKF2 odometry, camera depth and EGO in each vehicle's local ENU frame."""
    ns = vehicle_ns(uav_id)
    frame = f"uav{uav_id}/odom" if uav_id else "odom"
    tf = tf_topics(ns)
    perception = Path(get_package_share_directory("drone_perception")) / "config/perception.yaml"
    planner = Path(get_package_share_directory("drone_planning"))
    plan_file = planner / "config/planning.yaml"
    if not plan_file.is_file():
        raise RuntimeError("Build drone_planning with EGO before starting navigation")
    clock = {"use_sim_time": False}
    options = {"uav_id": uav_id, "optimization/max_vel": 0.3, "optimization/max_acc": 0.4}
    pose_params = []
    depth_params = [node_params(perception, "depth_cloud_node", ns)]
    map_params = [node_params(perception, "/spr/occupancy_node", ns)]
    image = "/camera/camera/depth/image_rect_raw"
    info = "/camera/camera/depth/camera_info"
    if mapping_params:
        config = Path(mapping_params).expanduser()
        if not config.is_file():
            raise RuntimeError(f"Missing measured camera/map settings: {config}")
        pose_params.append(node_params(config, "ekf_pose", ns))
        depth_params.append(node_params(config, "depth_cloud_node", ns))
        map_params.append(node_params(config, "/spr/occupancy_node", ns))
    pose_params.extend([clock, {"odom_frame": frame}])
    map_params.extend([clock, {"fixed_frame": frame, "uav_id": uav_id}])
    depth_params.append(clock)
    nodes = [
        Node(package="drone_bringup", executable="ekf_pose.py",
             namespace=ns,
             parameters=pose_params, remappings=tf, output="screen"),
        Node(package="drone_perception", executable="depth_cloud_node", namespace=ns,
             parameters=depth_params,
             remappings=[("depth/image", ns + image), ("depth/camera_info", ns + info),
                         ("depth/points", ns + "/spr/perception/points")]),
        Node(package="drone_perception", executable="occupancy_node", namespace=ns + "/spr",
             parameters=map_params,
             remappings=tf + [("depth/points", ns + "/spr/perception/points")]),
        Node(package="drone_planning", executable="ego_preview", namespace=ns,
             parameters=[node_params(plan_file, "ego_preview", ns), clock, options],
             output="screen"),
    ]
    if rviz:
        displays = [(topic, ns + topic) for topic in (
            "/spr/occupied", "/spr/blocked", "/spr/preview", "/goal_pose", "/spr/map/observations"
        )] if ns else []
        nodes.append(Node(package="rviz2", executable="rviz2", namespace=ns,
                          arguments=["-d", str(planner / "rviz/ego.rviz"), "-f", frame],
                          remappings=tf + displays, parameters=[clock]))
    return nodes
