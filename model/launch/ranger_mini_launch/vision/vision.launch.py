import math
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from aether_device_launch import claim_group, hardware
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
    vehicle = Path(get_package_share_directory("ranger_mini_launch")) / "vision" / "config"
    common = Path(get_package_share_directory("aether_vision_control")) / "config"
    params = read_config(vehicle / "capabilities.yaml", "vision", "allowed_features")
    for name, keys in (
        ("apriltag", ("apriltag_side_m", "apriltag_stop_m")),
        ("qr", ("qr_side_m", "qr_follow_m")),
    ):
        params.update(read_config(common / f"{name}.yaml", "/aether_vision_control",
                                  "ros__parameters", keys))
    params["vehicle_id"] = ParameterValue(os.getenv("AETHER_VEHICLE_ID", "aether-001"), value_type=str)
    hw = hardware(vehicle.parents[1])
    media = hw["media"]
    allowed = set(params.pop("vision.allowed_features", [])).intersection(
        hw["compute"]["allowed_features"], {1, 2})
    if not media["color"] or not hw["vision_mount"]:
        allowed.clear()
    # Known-size targets can use PnP. QR with no metric size needs registered depth.
    if not media["aligned"] and params.get("qr_side_m", -1) <= 0:
        allowed.discard(2)
    if allowed:
        params["vision.allowed_features"] = sorted(allowed)
    params["use_aligned_depth"] = media["aligned"]
    params["nv12_socket"] = ParameterValue(media["socket"], value_type=str)
    params["color_input"] = ParameterValue(LaunchConfiguration("color_input"), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument("color_input", default_value=media["default"],
                              choices=media["inputs"]),
        OpaqueFunction(function=claim_group, args=['vision']),
        Node(package="aether_vision_control", executable="vision_control_node",
             name="aether_vision_control", parameters=[params], output="screen"),
    ])
