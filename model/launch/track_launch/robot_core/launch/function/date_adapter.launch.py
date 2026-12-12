from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.ros_adapters import get_ros_node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


def supervised_adapter(executable, name, params, fault_topic, attempt=1):
    adapter = Node(package='date_adapter', executable=executable,
                   name=name, parameters=[params], output='screen')

    def on_exit(event, context):
        if context.is_shutdown:
            return []
        reason = f'{name} exited (code {event.returncode})'
        if attempt >= 3:
            # The IMU can be in a child launch. Keep its terminal failure visible
            # to Core without shutting down the other adapter or the cloud pipeline.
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
                executable, name, params, fault_topic, attempt + 1)),
        ]

    return [RegisterEventHandler(OnProcessExit(target_action=adapter, on_exit=on_exit)), adapter]


def start_adapters(context):
    # Core includes this launch in a scoped group. Resolve substitutions before
    # that group exits so delayed retries reuse the original vehicle settings.
    params = LaunchConfiguration('params_file').perform(context)
    topic = LaunchConfiguration('adapter_failure_topic').perform(context)
    actions = supervised_adapter('airy_imu_adapter_buffered', 'airy_imu_adapter', params, topic)
    if LaunchConfiguration('start_filter').perform(context) == 'true':
        actions.extend(supervised_adapter('pointcloud_filter_node', 'pointcloud_filter', params, topic))
    return actions


def generate_launch_description():
    config = Path(__file__).resolve().parents[2] / 'config/function/date_adapter.yaml'
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value=str(config),
            description='Airy IMU and point cloud parameters for the track robot.',
        ),
        DeclareLaunchArgument('start_filter', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('adapter_failure_topic', default_value=''),
        OpaqueFunction(function=start_adapters),
    ])
