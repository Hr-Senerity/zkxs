from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from aether_device_launch import claim
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = get_package_share_path('aether_task_executor') / 'config/task_executor.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=str(config)),
        OpaqueFunction(function=claim, args=['task_executor']),
        Node(
            package='aether_task_executor',
            executable='task_executor_node',
            parameters=[LaunchConfiguration('params_file')],
            output='screen',
        ),
    ])
