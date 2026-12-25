from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from aether_device_launch import Owner


def start_camera(context):
    config = Path(LaunchConfiguration('config').perform(context))
    if not config.is_file():
        raise RuntimeError(f'Missing Orbbec configuration {config}')
    Owner('orbbec')
    parameters = [str(config)]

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
    default_config = PathJoinSubstitution([FindPackageShare('orbbec_drive'), 'config', 'orbbec.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config),
        OpaqueFunction(function=start_camera),
    ])
