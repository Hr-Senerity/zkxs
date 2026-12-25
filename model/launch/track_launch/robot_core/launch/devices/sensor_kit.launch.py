import runpy

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from aether_device_launch import enabled, hardware


def generate_launch_description():
    config = get_package_share_path('track_launch') / 'robot_core/config'
    enabled(config / 'startup.yaml', 'sensor_kit')
    hw = hardware(config.parents[1])
    selected = hw['mounts']
    share = get_package_share_path(selected['package'])
    runpy.run_path(str(config.parents[1] / 'vehicle_config.py'))['check_mounts'](
        share / 'urdf' / selected['urdf'], hw)
    driver = share / 'launch' / selected['launch']
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(driver)),
            launch_arguments={key: hw['identity'][key] for key in ('lidar_model', 'camera_model')}.items()),
    ])
