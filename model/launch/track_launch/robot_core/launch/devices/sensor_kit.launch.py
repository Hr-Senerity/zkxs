from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from zkxs_device_launch import enabled, claim


def generate_launch_description():
    config = get_package_share_path('track_launch') / 'robot_core/config'
    enabled(config / 'startup.yaml', 'sensor_kit')
    driver = get_package_share_path('track_sensor_kit') / 'launch/track_sensor_kit.launch.py'
    return LaunchDescription([
        OpaqueFunction(function=claim, args=['sensor_kit']),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(driver))),
    ])
