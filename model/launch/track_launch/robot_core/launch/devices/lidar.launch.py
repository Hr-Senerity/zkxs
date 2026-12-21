from ament_index_python.packages import get_package_share_path
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from zkxs_device_launch import enabled, Owner, hardware
from time import monotonic

from composition_interfaces.srv import ListNodes, LoadNode
from launch import LaunchDescription
from launch.actions import (
    EmitEvent, IncludeLaunchDescription, LogInfo, OpaqueFunction,
    RegisterEventHandler, TimerAction,
)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.actions.load_composable_nodes import get_composable_node_load_request
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.ros_adapters import get_ros_node


def generate_launch_description():
    core = get_package_share_path('track_launch') / 'robot_core'
    enabled(core / 'config/startup.yaml', 'lidar')
    config = core / 'config/function/date_adapter.yaml'
    params_file = str(config)
    selected = hardware(core.parent)['lidar']
    driver_config = ParameterValue(str(core / 'config/devices' / selected['config']), value_type=str)
    intra_process = [{'use_intra_process_comms': True}]
    raw_topic = selected['raw']

    owner = None
    loaded = False

    def begin(context):
        nonlocal owner
        owner = Owner('lidar')
        context._zkxs_lidar = owner
        node = get_ros_node(context)
        started = monotonic()
        last = dict.fromkeys(('pointcloud_filter', 'airy_imu_adapter'))

        def pulse(name):
            def receive(message):
                last[name] = (monotonic(), message.data)
            return receive

        for name in last:
            node.create_subscription(String, f'/lidar_pipeline/s{owner.session}/{name}',
                                     pulse(name), qos_profile_sensor_data)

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
        return start_pipeline(1)

    def start_pipeline(attempt):
        # Pending load requests from a failed attempt must never reach its replacement.
        container_name = 'lidar_pipeline' if attempt == 1 else f'lidar_pipeline_retry_{attempt - 1}'
        exited = False

        container = Node(
            name=container_name,
            namespace='',
            package='rclcpp_components',
            executable='component_container_isolated',
            output='screen',
        )
        components = [
            ComposableNode(
                package='date_adapter',
                plugin='date_adapter::PointCloudFilterNode',
                name='pointcloud_filter',
                remappings=[('~/output_pulse', f'/lidar_pipeline/s{owner.session}/pointcloud_filter')],
                parameters=[params_file, {'topics.input_cloud': raw_topic}],
                extra_arguments=intra_process,
            ),
            ComposableNode(
                package=selected['package'],
                plugin=selected['plugin'],
                name=selected['node'],
                parameters=[{
                    'config_path': driver_config,
                    'point_cloud_topic': raw_topic,
                }],
                extra_arguments=intra_process,
            ),
        ]

        # Launch's background loader can keep waiting on a dead manager during retry.
        # Own one cancellable async service request per attempt, in filter/SDK/list order.
        node = None
        client = None
        future = None
        deadline = None
        index = 0

        def close_client(*args):
            nonlocal client, future
            if future is not None and not future.done():
                future.cancel()
            future = None
            if client is not None:
                node.destroy_client(client)
                client = None

        def fail(reason):
            close_client()
            owner.report('NOT_READY: ' + reason)
            return [LogInfo(msg=f'LiDAR NOT_READY: {reason}'), EmitEvent(event=Shutdown(reason=reason))]

        def check_components(context):
            nonlocal node, client, future, deadline, index, loaded
            if exited or context.is_shutdown:
                return []
            if node is None:
                node = get_ros_node(context)
                deadline = monotonic() + 20.0
            if monotonic() >= deadline:
                return fail(f'{container_name} did not load both LiDAR components within 20 seconds')
            if future is not None and future.done():
                if future.cancelled() or future.exception() is not None:
                    return fail(f'{container_name}: component service failed')
                result = future.result()
                close_client()
                if index < len(components):
                    if not result.success:
                        return fail(f'{container_name}: {result.error_message}')
                    index += 1
                elif {'/pointcloud_filter', '/' + selected['node']}.issubset(result.full_node_names):
                    loaded = True
                    return []
            loading = index < len(components)
            if client is None:
                kind, action = (LoadNode, 'load_node') if loading else (ListNodes, 'list_nodes')
                client = node.create_client(kind, f'/{container_name}/_container/{action}')
            if future is None and client.service_is_ready():
                request = (get_composable_node_load_request(components[index], context)
                           if loading else ListNodes.Request())
                future = client.call_async(request)
            return [TimerAction(period=0.1, actions=[OpaqueFunction(function=check_components)])]

        def on_exit(event, context):
            nonlocal exited, loaded
            loaded = False
            exited = True
            if context.is_shutdown:
                return []
            close_client()
            if attempt == 3:
                reason = f'{container_name} exited (code {event.returncode}); both retries exhausted'
                owner.report("NOT_READY: " + reason)
                return [
                    LogInfo(msg=f'LiDAR NOT_READY: {reason}'),
                    EmitEvent(event=Shutdown(reason=reason)),
                ]
            return [
                LogInfo(msg=f'{container_name} exited (code {event.returncode}), retry {attempt}/2'),
                TimerAction(period=2.0, actions=start_pipeline(attempt + 1)),
            ]

        return [
            RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=close_client)])),
            RegisterEventHandler(OnProcessExit(target_action=container, on_exit=on_exit)),
            container,
            OpaqueFunction(function=check_components),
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
