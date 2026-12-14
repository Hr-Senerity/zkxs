from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from zkxs_device_launch import enabled


def generate_launch_description():
    config = get_package_share_path('track_launch') / 'robot_core/config'
    enabled(config / 'startup.yaml', 'track_drive')
    driver = get_package_share_path('track_sdk') / 'launch/track_sdk.launch.py'
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(driver)),
            launch_arguments={'config': str(config / 'devices/track_sdk.yaml')}.items()),
    ])
