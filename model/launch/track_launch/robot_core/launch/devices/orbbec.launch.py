from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from zkxs_device_launch import enabled


def generate_launch_description():
    config = get_package_share_path('track_launch') / 'robot_core/config'
    enabled(config / 'startup.yaml', 'orbbec')
    driver = get_package_share_path('orbbec_drive') / 'launch/orbbec_drive.launch.py'
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(driver)),
            launch_arguments={'config': str(config / 'devices/orbbec.yaml')}.items()),
    ])
