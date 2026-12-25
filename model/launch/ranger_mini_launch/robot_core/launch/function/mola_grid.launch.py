from pathlib import Path

from launch import LaunchDescription
from aether_device_launch import claim_group
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(__file__).resolve().parents[2] / 'config/function/mola_grid.yaml'
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value=str(config),
            description='Parameter file for the standalone occupancy grid node.',
        ),
        OpaqueFunction(function=claim_group, args=['mola_grid']),
        Node(
            package='aether_mola_grid', executable='aether_mola_grid', name='aether_mola_grid',
            parameters=[LaunchConfiguration('params_file')], output='screen',
        ),
    ])
