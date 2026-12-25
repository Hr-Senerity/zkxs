from pathlib import Path
import runpy

from ament_index_python.packages import get_package_share_path
from launch.actions import EmitEvent
from launch.events import Shutdown
from aether_device_launch import Owner, hardware

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.ros_adapters import get_ros_node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


def supervised_adapter(executable, name, params, fault_topic, owner, attempt=1):
    adapter = Node(package='date_adapter', executable=executable,
                   name=name, parameters=params if isinstance(params, list) else [params],
                   remappings=[('~/output_pulse', f'/lidar_pipeline/s{owner.session}/{name}')]
                   if owner else [], output='screen')

    def on_exit(event, context):
        if context.is_shutdown:
            return []
        reason = f'{name} exited (code {event.returncode})'
        if attempt >= 3:
            if owner:
                owner.report(f'NOT_READY: {reason}, both retries exhausted')
                return [LogInfo(msg=reason), EmitEvent(event=Shutdown(reason=reason))]
            if fault_topic:
                node = get_ros_node(context)
                fault = node.create_publisher(
                    String, fault_topic,
                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
                fault.publish(String(data=name))
            return [LogInfo(msg=f'LiDAR NOT_READY: {reason}, both retries exhausted')]
        return [
            LogInfo(msg=f'{reason}, retry {attempt}/2 in 2 seconds'),
            TimerAction(period=2.0, actions=supervised_adapter(
                executable, name, params, fault_topic, owner, attempt + 1)),
        ]

    return [RegisterEventHandler(OnProcessExit(target_action=adapter, on_exit=on_exit)), adapter]


def start_adapters(context):
    # Core includes this launch in a scoped group. Resolve substitutions before
    # that group exits so delayed retries reuse the original vehicle settings.
    params = LaunchConfiguration('params_file').perform(context)
    topic = LaunchConfiguration('adapter_failure_topic').perform(context)
    package = get_package_share_path('ranger_mini_launch')
    hw = hardware(package)
    box = runpy.run_path(str(package / 'vehicle_config.py'))['check_sources'](
        package / 'robot_core/config', hw['lidar'], hw['imu'], hw['identity']['lidar_model'], Path(params))
    owner = getattr(context, '_aether_lidar', None)
    if owner is None:
        Owner('lidar')  # Standalone replay excludes the hardware pipeline.
    Owner('airy_imu_adapter')
    if owner or LaunchConfiguration('start_filter').perform(context) == 'true':
        Owner('pointcloud_filter')
    imu_params = [params]
    if hw['lidar']['network'] == 'livox_ipv4':
        # Already in the LiDAR axes. Never reuse the Airy DIFOP transform or bias.
        imu_params.append({'calibration.rotation_xyzw': hw['imu']['rotation_xyzw'],
                           'calibration.angular_velocity_bias_rad_s': [0.0, 0.0, 0.0]})
    actions = supervised_adapter(hw['imu']['adapter'], 'airy_imu_adapter', imu_params, topic, owner)
    if LaunchConfiguration('start_filter').perform(context) == 'true':
        actions.extend(supervised_adapter('pointcloud_filter_node', 'pointcloud_filter', [params, box], topic, owner))
    return actions


def generate_launch_description():
    config = get_package_share_path('ranger_mini_launch') / 'robot_core/config/function/date_adapter.yaml'
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value=str(config),
            description='Airy IMU and point cloud parameters for Ranger Mini.',
        ),
        DeclareLaunchArgument('start_filter', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('adapter_failure_topic', default_value=''),
        OpaqueFunction(function=start_adapters),
    ])
