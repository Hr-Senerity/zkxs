from ament_index_python.packages import get_package_share_path
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from aether_device_launch import enabled, Owner, hardware
from time import monotonic

from launch import LaunchDescription
from launch.actions import (
    EmitEvent, IncludeLaunchDescription, LogInfo, OpaqueFunction,
    RegisterEventHandler, TimerAction,
)
from launch.event_handlers import OnProcessExit, OnProcessIO
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.ros_adapters import get_ros_node


def generate_launch_description():
    core = get_package_share_path('ranger_mini_launch') / 'robot_core'
    enabled(core / 'config/startup.yaml', 'lidar')
    params_file = str(core / 'config/function/date_adapter.yaml')
    hw = hardware(core.parent)
    selected = hw['lidar']
    driver_args = [
        selected['package'], selected['plugin'], selected['node'],
        str(core / 'config/devices' / selected['config']), selected['raw'],
    ]
    if selected['network'] == 'livox_ipv4':
        if not hw['host_interface']:
            raise ValueError('MID-360S requires AETHER_LIDAR_HOST_INTERFACE')
        driver_args.extend([hw['host_interface'], hw['imu']['raw']])

    owner = None
    loaded = False
    started = None
    last = dict.fromkeys(('pointcloud_filter', 'airy_imu_adapter'))

    def begin(context):
        nonlocal owner
        owner = Owner('lidar')
        context._aether_lidar = owner
        node = get_ros_node(context)

        def imu_pulse(message):
            last['airy_imu_adapter'] = (monotonic(), message.data)

        node.create_subscription(String, f'/lidar_pipeline/s{owner.session}/airy_imu_adapter',
                                 imu_pulse, qos_profile_sensor_data)

        def report():
            now = monotonic()
            stale = [name for name, sample in last.items()
                     if not sample or now - sample[0] >= 1 or sample[1] == 'STALE']
            if not loaded or (now - started < 5 and any(last[name] is None for name in stale)):
                owner.report('STARTING')
            elif stale:
                owner.report('STALE: ' + ', '.join(stale))
            elif last['pointcloud_filter'][1] == 'EMPTY':
                owner.report('EMPTY: pointcloud_filter')
            else:
                owner.report('READY' if all(x[1] == 'READY' for x in last.values()) else 'STARTING')

        node.create_timer(0.5, report, clock=Clock(clock_type=ClockType.STEADY_TIME))
        return start_pipeline(context, 1)

    def start_pipeline(context, attempt):
        nonlocal started, loaded
        if context.is_shutdown:
            return []
        started = monotonic()
        loaded = False
        last['pointcloud_filter'] = None
        exited = False
        pending = b''
        node = get_ros_node(context)
        topic = f'/lidar_pipeline/s{owner.session}/a{attempt}/pointcloud_filter'

        def filter_pulse(message):
            if not exited:
                last['pointcloud_filter'] = (monotonic(), message.data)

        subscription = node.create_subscription(String, topic, filter_pulse, qos_profile_sensor_data)
        pipeline = Node(package='date_adapter', executable='lidar_pipeline', output='screen',
                        arguments=[params_file, topic, *driver_args,
                                   *[f'{k}:={v}' for k, v in hw['box'].items()]])

        def on_stdout(event):
            # The child acknowledges both constructors locally, without DDS discovery.
            nonlocal loaded, pending
            if not exited and not loaded:
                pending += event.text
                if b'AETHER_LIDAR_LOADED\n' in pending:
                    loaded = True
                pending = pending[-32:]

        def deadline(context):
            if loaded or exited or context.is_shutdown:
                return []
            reason = 'lidar_pipeline did not load both LiDAR components within 20 seconds'
            owner.report('NOT_READY: ' + reason)
            return [LogInfo(msg=f'LiDAR NOT_READY: {reason}'), EmitEvent(event=Shutdown(reason=reason))]

        def on_exit(event, context):
            nonlocal exited, loaded
            exited = True
            loaded = False
            if context.is_shutdown:
                return []
            node.destroy_subscription(subscription)
            reason = f'lidar_pipeline exited (code {event.returncode})'
            if attempt == 3:
                reason += ', both retries exhausted'
                owner.report('NOT_READY: ' + reason)
                return [LogInfo(msg=f'LiDAR NOT_READY: {reason}'), EmitEvent(event=Shutdown(reason=reason))]
            owner.report('STARTING')
            return [
                LogInfo(msg=f'{reason}, retry {attempt}/2 in 2 seconds'),
                TimerAction(period=2.0, actions=[
                    OpaqueFunction(function=start_pipeline, args=[attempt + 1])]),
            ]

        return [
            RegisterEventHandler(OnProcessIO(target_action=pipeline, on_stdout=on_stdout)),
            RegisterEventHandler(OnProcessExit(target_action=pipeline, on_exit=on_exit)),
            pipeline,
            TimerAction(period=20.0, actions=[OpaqueFunction(function=deadline)]),
        ]

    return LaunchDescription([
        OpaqueFunction(function=begin),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(core / 'launch/function/date_adapter.launch.py')),
            launch_arguments={
                'params_file': params_file,
                'start_filter': 'false',
            }.items(),
        ),
    ])
