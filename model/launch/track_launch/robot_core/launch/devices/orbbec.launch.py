from pathlib import Path

from launch import LaunchDescription
from launch.actions import LogInfo, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start_camera(context):
    config = Path(__file__).resolve().parents[2] / 'config/devices/orbbec.yaml'
    serial = LaunchConfiguration('orbbec_serial', default='').perform(context)
    parameters = [str(config)]
    if serial:
        parameters.append({'serial_number': serial})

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
    return LaunchDescription([OpaqueFunction(function=start_camera)])
