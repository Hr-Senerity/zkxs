import asyncio
import os

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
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
    defaults = get_package_share_path('zkxs_vehicle_gateway') / 'config/gateway.yaml'
    return LaunchDescription([
        Node(
            package='zkxs_vehicle_gateway', executable='vehicle_gateway_node', output='screen',
            parameters=[str(defaults), {
                'identity_directory': identity,
                'vehicle_id': os.environ['ZKXS_VEHICLE_ID'],
                'vehicle_name': os.environ['ZKXS_GATEWAY_NAME'],
                'port': int(os.environ['ZKXS_GATEWAY_PORT']),
                'bind_addresses': os.environ['ZKXS_GATEWAY_ADDRESSES'].split(','),
            }],
        ),
    ])
