from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from aether_device_launch import claim
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = get_package_share_path('aether_velocity_arbiter') / 'config/velocity_arbiter.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=str(config)),
        OpaqueFunction(function=claim, args=['velocity_arbiter']),
        Node(
            package='aether_velocity_arbiter',
            executable='velocity_arbiter_node',
            name='aether_velocity_arbiter',
            parameters=[LaunchConfiguration('params_file')],
            output='screen',
        ),
    ])
