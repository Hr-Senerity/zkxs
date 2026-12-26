import os
from pathlib import Path
import runpy

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from aether_device_launch import Owner


def start_camera(context, cameras, resolve):
    config = Path(LaunchConfiguration('config').perform(context))
    if not config.is_file():
        raise RuntimeError(f'Missing Orbbec configuration {config}')
    model = LaunchConfiguration('camera_model').perform(context)
    params = resolve(config, cameras[model], model, require_models=False)
    # Pass only the selected values. Keep serial numbers, ports and empty strings as strings.
    parameters = [{k: ParameterValue(v, value_type=str) if isinstance(v, str) else v
                   for k, v in params.items()}]
    Owner('orbbec')

    def attempt(number):
        camera = Node(
            package='orbbec_camera', executable='orbbec_camera_node',
            name='camera', namespace='/camera', parameters=parameters, output='screen',
        )

        def on_exit(event, launch_context):
            if launch_context.is_shutdown:
                return []
            if number == 3:
                raise RuntimeError(
                    f'Orbbec driver PID {event.pid} exited (code {event.returncode}); '
                    'both retries exhausted'
                )
            return [
                LogInfo(msg=f'Orbbec driver PID {event.pid} exited, retry {number}/2 in 2 seconds'),
                TimerAction(period=2.0, actions=attempt(number + 1)),
            ]

        return [RegisterEventHandler(OnProcessExit(target_action=camera, on_exit=on_exit)), camera]

    return attempt(1)


def generate_launch_description():
    package = get_package_share_path('orbbec_drive')
    resolver = runpy.run_path(str(package / 'vehicle_config.py'))
    table = resolver['mapping'](get_package_share_path('aether_device_launch') / 'config/hardware.yaml')
    profile = table['profiles'][os.environ.get('AETHER_VEHICLE_TYPE', 'track')]
    cameras = {model: table['camera'][model] for model in profile['compatible']['camera']
               if table['camera'][model]['package'] == 'orbbec_drive'}
    default = os.environ.get('AETHER_CAMERA_MODEL', profile['defaults']['camera'])
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=str(package / 'config/orbbec.yaml')),
        DeclareLaunchArgument('camera_model', default_value=default, choices=list(cameras)),
        OpaqueFunction(function=start_camera, args=[cameras, resolver['camera_parameters']]),
    ])
