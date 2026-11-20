import math
from pathlib import Path
import re
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
import yaml


def format_vector(value, label):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError(f'{label} requires three finite numbers')
    try:
        if all(type(component) in (int, float) and math.isfinite(component) for component in value):
            return ' '.join(str(float(component)) for component in value)
    except OverflowError:
        pass
    raise ValueError(f'{label} requires three finite numbers')


def build_description(urdf_path, extrinsics_path):
    config = yaml.safe_load(extrinsics_path.read_text(encoding='utf-8'))
    if not isinstance(config, dict) or set(config) != {'sensors'}:
        raise ValueError('Extrinsics YAML requires a sensors mapping')
    sensors = config['sensors']
    if not isinstance(sensors, dict):
        raise ValueError('Extrinsics YAML requires a sensors mapping')

    robot = ET.parse(urdf_path).getroot()
    frames = {'base_link'}
    for sensor, calibration in sensors.items():
        if not isinstance(calibration, dict) or type(calibration.get('enabled')) is not bool:
            raise ValueError(f'{sensor}: enabled must be a YAML boolean')
        if not calibration['enabled']:
            continue

        frame = calibration.get('frame_id')
        if not isinstance(frame, str) or not re.fullmatch(
            r'[A-Za-z0-9_][A-Za-z0-9_/-]*', frame
        ) or frame.endswith('/') or '//' in frame:
            raise ValueError(f'{sensor}: frame_id must be a valid TF frame without a leading slash')
        if frame in frames:
            raise ValueError(f'{sensor}: duplicate or reserved frame_id {frame!r}')
        xyz = format_vector(calibration.get('xyz_m'), f'{sensor}.xyz_m')
        rpy = format_vector(calibration.get('rpy_rad'), f'{sensor}.rpy_rad')

        frames.add(frame)
        ET.SubElement(robot, 'link', name=frame)
        joint = ET.SubElement(robot, 'joint', name=f'{frame}_mount', type='fixed')
        ET.SubElement(joint, 'parent', link='base_link')
        ET.SubElement(joint, 'child', link=frame)
        ET.SubElement(joint, 'origin', xyz=xyz, rpy=rpy)
    return robot


def start_state_publisher(context):
    share = Path(FindPackageShare('track_sensor_kit').perform(context))
    extrinsics = Path(LaunchConfiguration('extrinsics_file').perform(context)).expanduser()
    robot = build_description(share / 'urdf' / 'track_sensor_kit.urdf', extrinsics)
    if robot.find('joint') is None:
        return [LogInfo(msg='track_sensor_kit: no calibrated sensor mounts are enabled')]
    description = ParameterValue(ET.tostring(robot, encoding='unicode'), value_type=str)
    return [Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='track_sensor_kit_state_publisher',
        parameters=[{'robot_description': description}],
        output='screen',
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'extrinsics_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('track_sensor_kit'), 'config', 'sensor_extrinsics.yaml',
            ]),
            description='Vehicle sensor poses relative to base_link.',
        ),
        OpaqueFunction(function=start_state_publisher),
    ])
