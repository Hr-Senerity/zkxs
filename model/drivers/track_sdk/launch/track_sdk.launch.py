from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default = PathJoinSubstitution([FindPackageShare("track_sdk"), "config", "track_sdk.yaml"])
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default),
        Node(package="track_sdk", executable="track_sdk_node",
             output="screen", parameters=[LaunchConfiguration("config")]),
    ])
