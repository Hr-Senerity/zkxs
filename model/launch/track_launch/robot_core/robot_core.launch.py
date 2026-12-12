import asyncio
import os
import re
from pathlib import Path
from time import monotonic
from uuid import uuid4

from ament_index_python.packages import get_package_share_path
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from std_msgs.msg import String
from rclpy.clock import Clock, ClockType
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from launch import LaunchDescription
from launch.actions import (
    ExecuteProcess, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.ros_adapters import get_ros_node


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
    default_preview = '/rslidar_points_filtered'
    preview_topic = os.environ.get('ZKXS_POINTCLOUD_PREVIEW_TOPIC') or default_preview
    # Same literal ROS topic syntax as the host preflight. Direct launch bypasses deploy.
    warnings = []
    if not re.fullmatch(r'(?:~/|/)?[A-Za-z_][A-Za-z0-9_]*(?:/[A-Za-z_][A-Za-z0-9_]*)*', preview_topic):
        warnings.append(LogInfo(msg=f'[WARN] Invalid ZKXS_POINTCLOUD_PREVIEW_TOPIC, using {default_preview}'))
        preview_topic = default_preview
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
    actions.extend(warnings)
    actions.extend(critical)
    track = get_package_share_path('track_sdk')
    config = os.environ.get('ZKXS_TRACK_CONFIG') or str(track / 'config/track_sdk.yaml')
    actions.append(include(track / 'launch/track_sdk.launch.py', config=config))
    if os.environ.get('ZKXS_SENSOR_KIT_ENABLED', 'true').lower() == 'true':
        actions.append(include(core / 'devices/sensor_kit.launch.py'))
    if os.environ.get('ZKXS_ORBBEC_ENABLED', 'false').lower() == 'true':
        actions.append(include(core / 'devices/orbbec.launch.py'))
    # Monitor both the composed and external/replay paths without a cloud reader.
    lidar_config = os.environ.get('ZKXS_AIRY_CONFIG')
    failure = None
    # Only consume terminal failures from this Core session, including its child launch.
    fault_topic = f'/lidar_pipeline/_adapter_failure_{uuid4().hex}'

    def monitor(context):
        node = get_ros_node(context)
        diagnostics = node.create_publisher(DiagnosticArray, '/diagnostics', 10)
        started = monotonic()
        last = dict.fromkeys(('pointcloud_filter', 'airy_imu_adapter'))

        failed_adapters = set()

        def adapter_failed(message):
            if message.data in last:
                failed_adapters.add(message.data)

        node.create_subscription(
            String, fault_topic, adapter_failed,
            QoSProfile(depth=2, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        def pulse(name):
            def received(message):
                last[name] = (monotonic(), message.data)
            return received

        for name in last:
            node.create_subscription(String, f'/{name}/output_pulse', pulse(name),
                                     qos_profile_sensor_data)

        def report():
            now = monotonic()
            stale = [name for name, sample in last.items()
                     if sample is None or now - sample[0] >= 1.0 or sample[1] == 'STALE']
            if failure:
                level, reason = DiagnosticStatus.ERROR, failure
            elif failed_adapters:
                level = DiagnosticStatus.ERROR
                reason = 'NOT_READY: adapter retries exhausted: ' + ', '.join(sorted(failed_adapters))
            elif lidar_config == '' and all(stamp is None for stamp in last.values()):
                level, reason = DiagnosticStatus.WARN, 'STARTING: waiting for external data'
            elif now - started < 5.0 and any(last[name] is None for name in stale):
                level, reason = DiagnosticStatus.WARN, 'STARTING'
            elif stale:
                level, reason = DiagnosticStatus.ERROR, 'STALE: ' + ', '.join(stale)
            elif last['pointcloud_filter'][1] == 'EMPTY':
                level, reason = DiagnosticStatus.WARN, 'EMPTY: pointcloud_filter'
            elif all(sample[1] == 'READY' for sample in last.values()):
                level, reason = DiagnosticStatus.OK, 'READY'
            else:
                level, reason = DiagnosticStatus.WARN, 'STARTING'
            status = DiagnosticStatus(level=level, name='zkxs/lidar_pipeline',
                                      message=reason, hardware_id='airy_lidar')
            message = DiagnosticArray(status=[status])
            message.header.stamp = node.get_clock().now().to_msg()
            diagnostics.publish(message)

        node.create_timer(0.5, report, clock=Clock(clock_type=ClockType.STEADY_TIME))
        return []

    actions.append(OpaqueFunction(function=monitor))
    if lidar_config == '':
        actions.append(include(core / 'function/date_adapter.launch.py', adapter_failure_topic=fault_topic))
    else:
        default_config = core.parent / 'config/devices/airy.yaml'
        # Keep the child launch shutdown local to the LiDAR processes.
        lidar = ExecuteProcess(
            cmd=['ros2', 'launch', str(core / 'function/lidar_pipeline.launch.py'),
                 f'config_path:={lidar_config or default_config}', f'adapter_failure_topic:={fault_topic}'],
            name='lidar_pipeline_supervisor', output='screen',
            sigterm_timeout='12',
        )

        def lidar_exit(event, context):
            nonlocal failure
            if context.is_shutdown:
                return []
            reason = f'LiDAR NOT_READY: pipeline stopped (exit {event.returncode})'
            failure = reason
            return [LogInfo(msg=reason + '; Core gateway, Task and velocity arbiter remain active')]

        actions.extend([
            RegisterEventHandler(OnProcessExit(target_action=lidar, on_exit=lidar_exit)),
            lidar,
        ])
    return LaunchDescription(actions)
