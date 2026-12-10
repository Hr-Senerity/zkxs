import asyncio
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def standby(context):
    future = asyncio.get_running_loop().create_future()
    context.add_completion_future(future)

    def stop(_context):
        if not future.done():
            future.set_result(None)

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=stop)])),
        LogInfo(msg='robot_core standby: waiting for shutdown'),
    ]


def generate_launch_description():
    identity = os.environ.get('ZKXS_GATEWAY_IDENTITY')
    if not identity:
        return LaunchDescription([OpaqueFunction(function=standby)])
    core = Path(__file__).resolve().parent / 'launch'
    gateway_config = (os.environ.get('ZKXS_GATEWAY_CONFIG') or
                      get_package_share_path('zkxs_vehicle_gateway') / 'config/gateway.yaml')
    executor_config = (os.environ.get('ZKXS_TASK_EXECUTOR_CONFIG') or
                       get_package_share_path('zkxs_task_executor') / 'config/task_executor.yaml')
    gateway_addresses = os.environ.get('ZKXS_GATEWAY_ADDRESSES', 'auto').strip()
    auto_bind = gateway_addresses == 'auto'
    interface_setting = os.environ.get('ZKXS_GATEWAY_INTERFACES', '')
    interfaces = [item.strip() for item in interface_setting.split(',') if item.strip()]
    preview_topic = os.environ.get('ZKXS_POINTCLOUD_PREVIEW_TOPIC') or '/rslidar_points_filtered'
    gateway = Node(
        package='zkxs_vehicle_gateway', executable='vehicle_gateway_node',
        name='zkxs_vehicle_gateway', output='screen',
        remappings=[('/rslidar_points', preview_topic)],
        parameters=[str(gateway_config), {
            'identity_directory': identity,
            'vehicle_id': os.environ['ZKXS_VEHICLE_ID'],
            'vehicle_name': os.environ['ZKXS_GATEWAY_NAME'],
            'port': int(os.environ['ZKXS_GATEWAY_PORT']),
            'bind_addresses': ['127.0.0.1'] if auto_bind else [
                item.strip() for item in gateway_addresses.split(',')],
            'auto_bind_ipv4': auto_bind,
            'discovery_status': True,
            **({'bind_interfaces': interfaces} if interfaces else {}),
            'nx_snapshot_path': os.environ.get('ZKXS_NX_SNAPSHOT_PATH', ''),
            'enable_map_management': True,
        }],
    )
    executor = Node(
        package='zkxs_task_executor', executable='task_executor_node',
        name='zkxs_task_executor', output='screen',
        parameters=[str(executor_config), {
            'vehicle_id': os.environ['ZKXS_VEHICLE_ID'],
            'state_file': os.environ.get('ZKXS_TASK_STATE_FILE',
                                         '/workspace/zkxs/maps/task_executor/state.cbor'),
            'enable_map_management': True,
            'enable_localization_mode_control': True,
            'enable_business_process_control': True,
            'program_navigation_map_topic': os.environ.get('ZKXS_NAVIGATION_MAP_TOPIC', '/map'),
            'program_navigation_map_file': os.environ.get('ZKXS_NAVIGATION_MAP_FILE', ''),
        }],
    )
    arbiter = Node(
        package='zkxs_velocity_arbiter', executable='velocity_arbiter_node', output='screen',
        parameters=[str(get_package_share_path('zkxs_velocity_arbiter') / 'config/velocity_arbiter.yaml')],
    )

    def include(path, **arguments):
        return GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items())])

    def critical_exit(event, context):
        if not context.is_shutdown:
            raise RuntimeError(f'Core process {event.process_name} exited ({event.returncode})')
        return []

    critical = [gateway, executor, arbiter]
    actions = [RegisterEventHandler(OnProcessExit(target_action=node, on_exit=critical_exit))
               for node in critical]
    actions.extend(critical)
    track = get_package_share_path('track_sdk')
    config = os.environ.get('ZKXS_TRACK_CONFIG') or str(track / 'config/track_sdk.yaml')
    actions.append(include(track / 'launch/track_sdk.launch.py', config=config))
    if os.environ.get('ZKXS_SENSOR_KIT_ENABLED', 'true').lower() == 'true':
        actions.append(include(core / 'devices/sensor_kit.launch.py'))
    if os.environ.get('ZKXS_ORBBEC_ENABLED', 'false').lower() == 'true':
        actions.append(include(core / 'devices/orbbec.launch.py'))
    lidar_config = os.environ.get('ZKXS_AIRY_CONFIG')
    # 未设置时使用包内配置，显式空值供无雷达部署使用。
    if lidar_config != '':
        default_config = core.parent / 'config/devices/airy.yaml'
        actions.append(include(core / 'function/lidar_pipeline.launch.py',
                               config_path=lidar_config or str(default_config)))
    return LaunchDescription(actions)
