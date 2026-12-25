import asyncio
import os
import re
import runpy
from time import monotonic

from ament_index_python.packages import get_package_share_path
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rclpy.clock import Clock, ClockType
from launch import LaunchDescription
from launch.actions import (
    ExecuteProcess, LogInfo, OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit, OnShutdown
from aether_device_launch import claim, policies, lidar_detail, hardware
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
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
    identity = os.environ.get('AETHER_GATEWAY_IDENTITY')
    if not identity:
        return LaunchDescription([OpaqueFunction(function=standby)])
    core = get_package_share_path('ranger_mini_launch') / 'robot_core'
    hw = hardware(core.parent)
    business = runpy.run_path(str(core.parent / 'vehicle_config.py'))['business_parameters'](
        core / 'config/function/business.yaml', hw)
    if not hw['drive']['enable_tx']:
        print('[MINI] Read-only CAN (enable_tx=false). Nav2 and the managed MOLA/Grid/Nav2 '
              'group cannot start. Point cloud preview remains independent.', flush=True)
    elif not business['task_executor']['enable_business_process_control']:
        print('[MINI] Navigation disabled: steering kinematics and sensor mounts await validation. '
              'Nav2 replay requires an isolated loopback network and domain 175.', flush=True)
    startup = policies(core / 'config/startup.yaml')

    def parameters(package, filename):
        defaults = get_package_share_path(package) / 'config' / filename
        override = business[package.removeprefix('aether_')]
        return [str(defaults), override] if override else [str(defaults)]

    gateway_addresses = os.environ.get('AETHER_GATEWAY_ADDRESSES', 'auto').strip()
    auto_bind = gateway_addresses == 'auto'
    interface_setting = os.environ.get('AETHER_GATEWAY_INTERFACES', '')
    interfaces = [item.strip() for item in interface_setting.split(',') if item.strip()]
    default_preview = hw['lidar']['filtered']
    preview_topic = os.environ.get('AETHER_POINTCLOUD_PREVIEW_TOPIC') or default_preview
    # Same literal ROS topic syntax as the host preflight. Direct launch bypasses deploy.
    warnings = []
    if not re.fullmatch(r'(?:~/|/)?[A-Za-z_][A-Za-z0-9_]*(?:/[A-Za-z_][A-Za-z0-9_]*)*', preview_topic):
        warnings.append(LogInfo(msg=f'[WARN] Invalid AETHER_POINTCLOUD_PREVIEW_TOPIC, using {default_preview}'))
        preview_topic = default_preview
    gateway = Node(
        package='aether_vehicle_gateway', executable='vehicle_gateway_node',
        name='aether_vehicle_gateway', output='screen',
        remappings=[('/lidar/points_filtered', preview_topic)],
        parameters=[*parameters('aether_vehicle_gateway', 'gateway.yaml'), {
            'identity_directory': identity,
            'lidar_diagnostic_id': hw['lidar']['diagnostic_id'],
            'battery_diagnostic_name': hw['drive']['battery_diagnostic_name'],
            'battery_hardware_id': hw['drive']['battery_hardware_id'],
            **{'hardware.' + k: ParameterValue(v, value_type=str) for k, v in hw['identity'].items()},
            'vehicle_id': os.environ['AETHER_VEHICLE_ID'],
            'vehicle_name': os.environ['AETHER_GATEWAY_NAME'],
            'port': int(os.environ['AETHER_GATEWAY_PORT']),
            'bind_addresses': ['127.0.0.1'] if auto_bind else [
                item.strip() for item in gateway_addresses.split(',')],
            'auto_bind_ipv4': auto_bind,
            'discovery_status': True,
            **({'bind_interfaces': interfaces} if interfaces else {}),
            'nx_snapshot_path': os.environ.get('AETHER_NX_SNAPSHOT_PATH', ''),
        }],
    )
    executor = Node(
        package='aether_task_executor', executable='task_executor_node',
        name='aether_task_executor', output='screen',
        parameters=[*parameters('aether_task_executor', 'task_executor.yaml'), {
            'vehicle_id': os.environ['AETHER_VEHICLE_ID'],
            'state_file': os.environ.get('AETHER_TASK_STATE_FILE',
                                         '/workspace/aether/maps/task_executor/state.cbor'),
            'program_vehicle_package': core.parent.name,
            'program_navigation_map_topic': os.environ.get('AETHER_NAVIGATION_MAP_TOPIC', '/map'),
            'program_navigation_map_file': os.environ.get('AETHER_NAVIGATION_MAP_FILE', ''),
        }],
    )
    arbiter = Node(
        package='aether_velocity_arbiter', executable='velocity_arbiter_node', output='screen',
        parameters=parameters('aether_velocity_arbiter', 'velocity_arbiter.yaml'),
    )

    def critical_exit(event, context):
        if not context.is_shutdown:
            raise RuntimeError(f'Core process {event.process_name} exited ({event.returncode})')
        return []

    critical = [gateway, executor, arbiter]
    actions = [RegisterEventHandler(OnProcessExit(target_action=node, on_exit=critical_exit))
               for node in critical]
    actions.extend(OpaqueFunction(function=claim, args=[name])
                   for name in ('gateway', 'task_executor', 'velocity_arbiter'))
    actions.extend(warnings)
    actions.extend(critical)
    started = monotonic()
    auto_failure = None

    def supervise(device):
        process = ExecuteProcess(
            cmd=['ros2', 'launch', 'ranger_mini_launch', device + '.launch.py'],
            name=device + '_supervisor', output='screen', sigterm_timeout='15')

        def exited(event, context):
            nonlocal auto_failure
            if context.is_shutdown:
                return []
            reason = f'{device} supervisor exited ({event.returncode})'
            if device == 'lidar' and event.returncode:
                auto_failure = 'NOT_READY: ' + reason
            return [LogInfo(msg=reason + '; Core remains active')]

        return [RegisterEventHandler(OnProcessExit(target_action=process, on_exit=exited)), process]

    def monitor(context):
        node = get_ros_node(context)
        diagnostics = node.create_publisher(DiagnosticArray, '/diagnostics', 10)

        def report():
            reason = lidar_detail(startup['lidar'], started)
            if auto_failure and reason == 'STARTING: automatic launch':
                reason = auto_failure
            if reason == 'READY':
                level = DiagnosticStatus.OK
            elif reason.startswith(('NOT_READY:', 'STALE:')):
                level = DiagnosticStatus.ERROR
            elif reason in ('DISABLED', 'WAITING_MANUAL', 'STOPPED'):
                level = DiagnosticStatus.OK
            else:
                level = DiagnosticStatus.WARN
            status = DiagnosticStatus(level=level, name='aether/lidar_pipeline',
                                      message=reason, hardware_id=hw['lidar']['diagnostic_id'])
            message = DiagnosticArray(status=[status])
            message.header.stamp = node.get_clock().now().to_msg()
            diagnostics.publish(message)

        node.create_timer(0.5, report, clock=Clock(clock_type=ClockType.STEADY_TIME))
        return []

    actions.append(OpaqueFunction(function=monitor))
    for name, mode in startup.items():
        actions.append(LogInfo(msg=f'{name}: {mode}'))
        if mode == 'auto':
            actions.extend(supervise(name))
    return LaunchDescription(actions)
