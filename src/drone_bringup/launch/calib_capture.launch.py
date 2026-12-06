"""Start the rig's RealSense driver and stereo board capture together."""
import math
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from drone_bringup.config import camera_parameters, capture_parameters, load_rig
from drone_bringup.ownership import DeviceLock


def boolean_argument(context, name):
    value = LaunchConfiguration(name).perform(context).lower()
    if value not in ("true", "false"):
        raise ValueError(f"{name} must be true or false")
    return value == "true"


def typed_parameters(parameters):
    # Launch otherwise YAML-parses string values, including numeric serials.
    return {key: ParameterValue(value, value_type=str) if isinstance(value, str) else value
            for key, value in parameters.items()}


def shutdown_after_exit(event, context):
    if context.is_shutdown:
        return []
    reason = f"{event.process_name} exited with code {event.returncode}"
    if event.returncode != 0:
        raise RuntimeError(reason)
    return [EmitEvent(event=Shutdown(reason=reason))]


def launch_setup(context):
    start_camera = boolean_argument(context, "start_camera")
    start_capture = boolean_argument(context, "start_capture")
    if not start_camera and not start_capture:
        raise ValueError("at least one of start_camera and start_capture must be true")

    rig_path = Path(LaunchConfiguration("rig_file").perform(context)).expanduser()
    rig = load_rig(rig_path)
    output_dir = Path(LaunchConfiguration("output_dir").perform(context)).expanduser().absolute()
    parameters = capture_parameters(rig, output_dir)
    parameters["show_ui"] = boolean_argument(context, "show_ui")
    timeout = LaunchConfiguration("input_timeout_sec").perform(context)
    parameters["input_timeout_sec"] = float(timeout) if timeout else float(rig["record"]["startup_timeout_s"])
    if not math.isfinite(parameters["input_timeout_sec"]) or parameters["input_timeout_sec"] <= 0:
        raise ValueError("input_timeout_sec must be finite and positive")

    actions = [LogInfo(msg=f"Calibration rig: {rig_path}")]
    if start_camera:
        camera = Node(
            package="realsense2_camera", executable="realsense2_camera_node",
            name="camera", namespace="/", output="screen",
            parameters=[typed_parameters(camera_parameters(rig))],
        )
        lock = DeviceLock("camera:" + rig["camera"]["serial_no"]).acquire()

        def camera_exited(event, launch_context):
            # Retain ownership through shutdown until the driver has stopped.
            lock.close()
            return shutdown_after_exit(event, launch_context)

        actions.extend([
            RegisterEventHandler(OnProcessExit(target_action=camera, on_exit=camera_exited)),
            camera,
        ])
    if start_capture:
        capture = Node(
            package="calibration", executable="capture", name="calibration_capture",
            namespace="/", output="screen", parameters=[typed_parameters(parameters)],
        )
        # A failed driver or capture stops its companion; GUI Q stops the camera.
        actions.extend([
            RegisterEventHandler(OnProcessExit(target_action=capture, on_exit=shutdown_after_exit)),
            LogInfo(msg=f"Capture sessions will be saved under: {output_dir}"),
            capture,
        ])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("rig_file", default_value=PathJoinSubstitution([
            FindPackageShare("drone_bringup"), "config", "rig", "d435i.yaml"]),
            description="Rig YAML providing camera, board and capture settings"),
        DeclareLaunchArgument("output_dir", default_value="runs/stereo/images",
            description="Parent for standalone PNG sessions (left/, right/, index.csv, meta.yaml). "
                        "Pass the printed session path to calibrate --session. "
                        "Use spr record --mode stereo to record a companion bag"),
        DeclareLaunchArgument("show_ui", default_value="true",
            description="Show preview (Q to finish). For headless capture set false and finish with Ctrl+C"),
        DeclareLaunchArgument("start_camera", default_value="true",
            description="Start and own the camera; false subscribes to an existing driver"),
        DeclareLaunchArgument("start_capture", default_value="true",
            description="Start capture; false starts only the camera"),
        DeclareLaunchArgument("input_timeout_sec", default_value="",
            description="Capture input timeout in seconds; empty uses rig startup_timeout_s"),
        OpaqueFunction(function=launch_setup),
    ])
