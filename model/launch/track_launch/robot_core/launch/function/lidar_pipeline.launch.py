from pathlib import Path
from time import monotonic

from composition_interfaces.srv import ListNodes
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, LogInfo, OpaqueFunction,
    RegisterEventHandler, TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.ros_adapters import get_ros_node
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    config = Path(__file__).resolve().parents[2] / 'config/function/date_adapter.yaml'
    params_file = LaunchConfiguration('params_file')
    driver_config = ParameterValue(LaunchConfiguration('config_path'), value_type=str)
    intra_process = [{'use_intra_process_comms': True}]
    raw_topic = '/rslidar_points'

    def start_pipeline(attempt):
        # Pending load requests from a failed attempt must never reach its replacement.
        container_name = 'lidar_pipeline' if attempt == 1 else f'lidar_pipeline_retry_{attempt - 1}'
        exited = False

        container = ComposableNodeContainer(
            name=container_name,
            namespace='',
            package='rclcpp_components',
            executable='component_container_isolated',
            output='screen',
            composable_node_descriptions=[
                ComposableNode(
                    package='date_adapter',
                    plugin='date_adapter::PointCloudFilterNode',
                    name='pointcloud_filter',
                    parameters=[params_file, {'topics.input_cloud': raw_topic}],
                    extra_arguments=intra_process,
                ),
                ComposableNode(
                    package='rslidar_sdk',
                    plugin='robosense::lidar::RslidarSdkComponent',
                    name='rslidar_sdk',
                    parameters=[{
                        'config_path': driver_config,
                        'point_cloud_topic': raw_topic,
                    }],
                    extra_arguments=intra_process,
                ),
            ],
        )

        node = None
        client = None
        future = None
        deadline = None

        def close_client():
            nonlocal client
            if client is not None:
                if future is not None and not future.done():
                    future.cancel()
                node.destroy_client(client)
                client = None

        def check_components(context):
            nonlocal node, client, future, deadline
            if exited or context.is_shutdown:
                return []
            if client is None:
                node = get_ros_node(context)
                client = node.create_client(
                    ListNodes, f'{container_name}/_container/list_nodes')
                deadline = monotonic() + 20.0
            if future is not None and future.done():
                expected = {'/pointcloud_filter', '/rslidar_sdk'}
                if expected.issubset(future.result().full_node_names):
                    close_client()
                    return []
                future = None
            if monotonic() >= deadline:
                close_client()
                reason = f'{container_name} did not load both LiDAR components within 20 seconds'
                return [
                    LogInfo(msg=f'LiDAR NOT_READY: {reason}; check the Airy configuration'),
                    EmitEvent(event=Shutdown(reason=reason)),
                ]
            if future is None and client.service_is_ready():
                future = client.call_async(ListNodes.Request())
            return [TimerAction(period=0.5, actions=[OpaqueFunction(function=check_components)])]

        def on_exit(event, context):
            nonlocal exited
            exited = True
            if context.is_shutdown:
                return []
            close_client()
            if attempt == 3:
                reason = f'{container_name} exited (code {event.returncode}); both retries exhausted'
                return [
                    LogInfo(msg=f'LiDAR NOT_READY: {reason}'),
                    EmitEvent(event=Shutdown(reason=reason)),
                ]
            return [
                LogInfo(msg=f'{container_name} exited (code {event.returncode}), retry {attempt}/2'),
                TimerAction(period=2.0, actions=start_pipeline(attempt + 1)),
            ]

        return [
            RegisterEventHandler(OnProcessExit(target_action=container, on_exit=on_exit)),
            container,
            OpaqueFunction(function=check_components),
        ]

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_path', description="Absolute path to this vehicle's Airy driver YAML.",
        ),
        DeclareLaunchArgument(
            'params_file', default_value=str(config),
            description='ROS parameters for the point cloud filter and IMU adapter.',
        ),
        DeclareLaunchArgument('adapter_failure_topic', default_value=''),
        *start_pipeline(1),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(Path(__file__).with_name('date_adapter.launch.py'))),
            launch_arguments={
                'params_file': params_file,
                'start_filter': 'false',
                'adapter_failure_topic': LaunchConfiguration('adapter_failure_topic'),
            }.items(),
        ),
    ])
