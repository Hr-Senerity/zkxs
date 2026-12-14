from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from zkxs_device_launch import claim
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    defaults = get_package_share_path('zkxs_vehicle_gateway') / 'config/gateway.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=str(defaults)),
        OpaqueFunction(function=claim, args=['gateway']),
        Node(
            package='zkxs_vehicle_gateway', executable='vehicle_gateway_node',
            parameters=[LaunchConfiguration('params_file')], output='screen',
        ),
    ])
