from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    values = [
        ('vehicle_id', 'ZKXS_VEHICLE_ID', 'zkxs-001', str),
        ('apriltag_side_m', 'ZKXS_APRILTAG_SIDE_M', '0.0', float),
        ('qr_side_m', 'ZKXS_QR_SIDE_M', '0.0', float),
    ]
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=EnvironmentVariable(env, default_value=default))
          for name, env, default, _ in values),
        Node(
            package='zkxs_vision_control',
            executable='vision_control_node',
            name='zkxs_vision_control',
            parameters=[{
                name: ParameterValue(LaunchConfiguration(name), value_type=kind)
                for name, _, _, kind in values
            }],
            output='screen',
        ),
    ])
