import runpy
from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from aether_device_launch import enabled, hardware


def generate_launch_description():
    config = get_package_share_path('ranger_mini_launch') / 'robot_core/config'
    enabled(config / 'startup.yaml', 'ranger_mini')
    selected = hardware(config.parents[1])['drive']
    runpy.run_path(str(config.parents[1] / 'vehicle_config.py'))['check_can'](selected['can_interface'], selected['enable_tx'])
    driver = get_package_share_path(selected['package']) / 'launch' / selected['launch']
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(driver)),
            launch_arguments={'config': str(config / 'devices' / selected['config']), 'replay_file': ''}.items()),
    ])
