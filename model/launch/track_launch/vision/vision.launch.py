import math
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from zkxs_device_launch import claim_group
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch.logging import get_logger
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


class UniqueLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        result = super().construct_mapping(node, deep)
        if len(result) != len(node.value):
            raise ValueError("duplicate YAML key")
        return result


def read_config(path, section, field, keys=None):
    try:
        data = yaml.load(path.read_text(encoding="utf-8"), Loader=UniqueLoader)
        if not isinstance(data, dict) or set(data) != {section}:
            raise ValueError(f"expected only {section}")
        group = data[section]
        if not isinstance(group, dict) or set(group) != {field}:
            raise ValueError(f"expected only {field}")
        values = group[field]
        if keys is None:
            if not isinstance(values, list) or any(
                type(item) is not int or not 0 < item <= 0x7fffffff for item in values
            ):
                raise ValueError("expected a list of IDs in 1..2147483647")
            # An empty list uses the node's typed empty integer array.
            return {"vision.allowed_features": values} if values else {}
        if not isinstance(values, dict) or set(values) != set(keys):
            raise ValueError(f"expected only {keys}")
        for key, value in values.items():
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError(f"{key} must be a finite number in metres")
        return {key: float(value) for key, value in values.items()}
    except (OSError, ValueError, OverflowError, yaml.YAMLError) as error:
        get_logger("vision").error(f"{path} ({section}.{field}): {error}")
        return {}


def generate_launch_description():
    vehicle = Path(get_package_share_directory("track_launch")) / "vision" / "config"
    common = Path(get_package_share_directory("zkxs_vision_control")) / "config"
    params = read_config(vehicle / "capabilities.yaml", "vision", "allowed_features")
    for name, keys in (
        ("apriltag", ("apriltag_side_m", "apriltag_stop_m")),
        ("qr", ("qr_side_m", "qr_follow_m")),
    ):
        params.update(read_config(common / f"{name}.yaml", "/zkxs_vision_control",
                                  "ros__parameters", keys))
    params["vehicle_id"] = ParameterValue(os.getenv("ZKXS_VEHICLE_ID", "zkxs-001"), value_type=str)
    # Match the selected vehicle's camera pool. A forced raw/mjpg launch remains available.
    path = vehicle.parents[1] / "robot_core/config/devices/orbbec.yaml"
    camera = yaml.load(path.read_text(encoding="utf-8"), Loader=UniqueLoader)
    options = camera["/camera/camera"]["ros__parameters"]
    enabled = options.get("enable_nv12_pool", False)
    socket = options.get("nv12_socket", "/run/zkxs-camera/nv12.sock")
    if type(enabled) is not bool or not isinstance(socket, str) or not socket.startswith("/"):
        raise ValueError(f"{path}: invalid enable_nv12_pool or nv12_socket")
    params["nv12_socket"] = ParameterValue(socket, value_type=str)
    params["color_input"] = ParameterValue(LaunchConfiguration("color_input"), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument("color_input", default_value="nv12" if enabled else "raw",
                              choices=["nv12", "raw", "mjpg"]),
        OpaqueFunction(function=claim_group, args=['vision']),
        Node(package="zkxs_vision_control", executable="vision_control_node",
             name="zkxs_vision_control", parameters=[params], output="screen"),
    ])
