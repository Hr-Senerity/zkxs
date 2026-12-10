from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    config = get_package_share_path('track_launch') / 'robot_core/config/devices/airy.yaml'
    driver = get_package_share_path('rslidar_sdk') / 'launch/start.py'
    return LaunchDescription([
        DeclareLaunchArgument('config_path', default_value=str(config),
                              description='Airy 雷达驱动 YAML 的绝对路径'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(driver)),
            launch_arguments={'config_path': LaunchConfiguration('config_path')}.items(),
        ),
    ])
