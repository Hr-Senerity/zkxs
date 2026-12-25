from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from aether_device_launch import claim
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config_path", description="Absolute path to this vehicle's Airy YAML"),
        OpaqueFunction(function=claim, args=['lidar']),
        Node(
            package="rslidar_sdk",
            executable="rslidar_sdk_node",
            output="screen",
            parameters=[{"config_path": LaunchConfiguration("config_path")}],
        ),
    ])
