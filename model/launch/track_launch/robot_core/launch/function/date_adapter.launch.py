import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(__file__).resolve().parents[2] / 'config/function/date_adapter.yaml'
    params = LaunchConfiguration('params_file')
    imu_params = [params]
    vehicle_config = os.environ.get('ZKXS_AIRY_IMU_CONFIG')
    if vehicle_config:
        # 车辆参数仅覆盖 IMU，点云过滤器继续读取原配置。
        if not Path(vehicle_config).is_file():
            raise FileNotFoundError(f'ZKXS_AIRY_IMU_CONFIG: {vehicle_config}')
        imu_params.append(vehicle_config)
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value=str(config),
            description='Airy IMU and point cloud parameters for the track robot.',
        ),
        Node(
            package='date_adapter', executable='airy_imu_adapter_buffered',
            name='airy_imu_adapter', parameters=imu_params, output='screen',
        ),
        Node(
            package='date_adapter', executable='pointcloud_filter_node',
            name='pointcloud_filter', parameters=[params], output='screen',
        ),
    ])
