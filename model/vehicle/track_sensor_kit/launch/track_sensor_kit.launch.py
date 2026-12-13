from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from zkxs_device_launch import claim
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    urdf = get_package_share_path('track_sensor_kit') / 'urdf' / 'track_sensor_kit.urdf'
    description = ParameterValue(urdf.read_text(encoding='utf-8'), value_type=str)
    return LaunchDescription([
        OpaqueFunction(function=claim, args=['sensor_kit']),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='track_sensor_kit_state_publisher',
            parameters=[{'robot_description': description}],
            output='screen',
        ),
    ])
