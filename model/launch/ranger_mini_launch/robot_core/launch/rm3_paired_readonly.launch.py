"""Start only the matched RM3 feedback / arbitration pair. No TX or grants."""
from pathlib import Path
from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from zkxs_device_launch import claim


def pair(context):
    replay = LaunchConfiguration("replay_file").perform(context)
    if LaunchConfiguration("source").perform(context) == "replay":
        if not replay or not Path(replay).is_file():
            raise ValueError("A regular replay_file is mandatory for replay")
    elif replay:
        raise ValueError("Conflicting sources")
    root = get_package_share_path("ranger_mini_launch") / "robot_core/config/devices"
    # Each node receives a namespaced parameter file. Force read-only even if a
    # shared deployment file is subsequently edited.
    return [
        *claim(context, "track_drive"), *claim(context, "velocity_arbiter"),
        Node(package="zkxs_velocity_arbiter", executable="velocity_arbiter_node",
             parameters=[str(root / "rm3_arbiter.yaml")], output="screen",
             on_exit=Shutdown(reason="arbiter exited")),
        Node(package="ranger_mini_sdk", executable="ranger_mini_sdk_node",
             parameters=[str(root / "ranger_mini_sdk.yaml"), {
                 "replay_file": ParameterValue(replay, value_type=str),
                 "enable_tx": False, "vehicle_verified": False,
                 "safety_verified": False, "calibration_verified": False}],
             output="screen", on_exit=Shutdown(reason="SDK exited")),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("source", default_value="replay", choices=["replay", "listen"]),
        DeclareLaunchArgument("replay_file", default_value=""),
        OpaqueFunction(function=pair),
    ])
