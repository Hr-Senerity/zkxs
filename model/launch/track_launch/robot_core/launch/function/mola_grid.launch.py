from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(__file__).resolve().parents[2] / 'config/function/mola_grid.yaml'
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value=str(config),
            description='Parameter file for the standalone occupancy grid node.',
        ),
        Node(
            package='zkxs_mola_grid', executable='zkxs_mola_grid', name='zkxs_mola_grid',
            parameters=[LaunchConfiguration('params_file')], output='screen',
        ),
    ])
