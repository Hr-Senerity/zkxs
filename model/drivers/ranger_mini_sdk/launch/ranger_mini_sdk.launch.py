import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def claim_drive(context):
    trace = LaunchConfiguration("replay_file").perform(context)
    if trace:
        if (os.getenv("ROS_DOMAIN_ID") != "175"
                or {dev.name for dev in Path("/sys/class/net").iterdir()} != {"lo"}):
            raise RuntimeError("CAN replay requires ROS domain 175 and loopback only")
        if not Path(trace).is_file():
            raise ValueError("CAN replay requires a regular recording file")
    try:
        from aether_device_launch import claim
    except ModuleNotFoundError as exc:
        if exc.name != "aether_device_launch":
            raise
        # Standalone builds keep the SocketCAN interface lock.
        return []
    # The project exposes one chassis lock shared by all drive implementations.
    return claim(context, "ranger_mini")


def generate_launch_description():
    cfg = PathJoinSubstitution([FindPackageShare("ranger_mini_sdk"), "config", "ranger_mini_sdk.yaml"])
    return LaunchDescription(
        [
            DeclareLaunchArgument("config", default_value=cfg),
            DeclareLaunchArgument("replay_file", default_value=""),
            OpaqueFunction(function=claim_drive),
            Node(
                package="ranger_mini_sdk",
                executable="ranger_mini_sdk_node",
                parameters=[
                    LaunchConfiguration("config"),
                    {"replay_file": ParameterValue(LaunchConfiguration("replay_file"), value_type=str)},
                ],
                output="screen",
            ),
        ]
    )
