"""Per-aircraft ROS names. ID zero preserves the original single-aircraft graph."""

from pathlib import Path

from launch.actions import DeclareLaunchArgument
import yaml


def vehicle_argument():
    return DeclareLaunchArgument("uav_id", default_value="0", choices=["0", "1", "2", "3", "4"],
                                 description="0 for legacy single-aircraft names, 1–4 for /uavN.")


def vehicle_ns(uav_id):
    if uav_id not in range(5):
        raise ValueError("uav_id must be 0–4")
    return f"/uav{uav_id}" if uav_id else ""


def tf_topics(ns):
    # RealSense and OpenVINS reuse local child names. Keep the entire TF tree private.
    return [(name, ns + name) for name in ("/tf", "/tf_static")] if ns else []


def node_params(path, name, ns):
    """Reuse the single-vehicle ROS YAML keys when running under /uavN."""
    if not ns:
        return str(path)
    params = yaml.safe_load(Path(path).read_text()) or {}
    full = ns + "/" + name.lstrip("/")
    for key in (full, full.lstrip("/"), name, name.lstrip("/"), "/" + name.lstrip("/"), "/**"):
        if key in params:
            return params[key]["ros__parameters"]
    return {}
