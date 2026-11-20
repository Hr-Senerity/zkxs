from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params_file = LaunchConfiguration('params_file')
    enable_imu = LaunchConfiguration('enable_imu')
    start_filter = LaunchConfiguration('start_pointcloud_filter')
    enable_box = LaunchConfiguration('enable_box_filter')
    enable_voxel = LaunchConfiguration('enable_voxel_filter')
    enable_deskew = LaunchConfiguration('enable_deskew')
    boolean_choices = ['true', 'false']

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('date_adapter'), 'config', 'date_adapter.yaml',
            ]),
            description='ROS parameters file with sections for the enabled nodes.',
        ),
        DeclareLaunchArgument(
            'enable_imu', default_value='true', choices=boolean_choices,
            description='Start the Airy IMU correction node.',
        ),
        DeclareLaunchArgument(
            'start_pointcloud_filter', default_value='true', choices=boolean_choices,
            description='Start the shared filter node so its filters can be changed at runtime.',
        ),
        DeclareLaunchArgument(
            'enable_box_filter', default_value='false', choices=boolean_choices,
            description='Initially enable the Box pass in the shared point cloud filter node.',
        ),
        DeclareLaunchArgument(
            'enable_voxel_filter', default_value='false', choices=boolean_choices,
            description='Initially enable the Voxel pass in the shared point cloud filter node.',
        ),
        DeclareLaunchArgument(
            'enable_deskew', default_value='false', choices=boolean_choices,
            description='Start lidar deskew with its configured raw cloud and motion inputs.',
        ),
        Node(
            package='date_adapter', executable='airy_imu_adapter_buffered',
            name='airy_imu_adapter', parameters=[params_file],
            condition=IfCondition(enable_imu), output='screen',
        ),
        Node(
            package='date_adapter', executable='pointcloud_filter_node',
            name='pointcloud_filter',
            parameters=[
                params_file,
                {
                    'box_filter.enabled': ParameterValue(enable_box, value_type=bool),
                    'voxel_filter.enabled': ParameterValue(enable_voxel, value_type=bool),
                },
            ],
            condition=IfCondition(start_filter),
            output='screen',
        ),
        Node(
            package='date_adapter', executable='nav_cloud_deskew',
            name='nav_cloud_deskew', parameters=[params_file],
            condition=IfCondition(enable_deskew), output='screen',
        ),
    ])
