import math
import os
from xml.dom import minidom

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro
import yaml
from aether_device_launch import StrictLoader, claim


def render(path, models, frames):
    doc = minidom.parse(str(path))
    # Xacro otherwise accepts a later macro with the same name.
    names = [m.getAttribute('name') for m in doc.getElementsByTagNameNS(
        'http://www.ros.org/wiki/xacro', 'macro')]
    if len(set(names)) != len(names):
        raise ValueError(f'{path}: duplicate mount macro')
    xacro.process_doc(doc, mappings=models)
    for frame in frames:
        joints = [child.parentNode for child in doc.getElementsByTagName('child')
                  if child.getAttribute('link') == frame]
        if len(joints) != 1 or joints[0].getAttribute('type') != 'fixed':
            raise ValueError(f'{path}: expected one fixed joint for {frame}')
        parents = joints[0].getElementsByTagName('parent')
        origins = joints[0].getElementsByTagName('origin')
        if len(parents) != 1 or parents[0].getAttribute('link') != 'base_link' or len(origins) != 1:
            raise ValueError(f'{path}: invalid base_link mount for {frame}')
        for key in ('xyz', 'rpy'):
            values = origins[0].getAttribute(key).split()
            if len(values) != 3 or not all(math.isfinite(float(v)) for v in values):
                raise ValueError(f'{path}: invalid {frame} {key}')
    return doc.toxml()


def generate_launch_description():
    registry = get_package_share_path('aether_device_launch') / 'config/hardware.yaml'
    with registry.open(encoding='utf-8') as stream:
        table = yaml.load(stream, Loader=StrictLoader)
    profile = table['profiles']['track']
    template = get_package_share_path('track_sensor_kit') / 'urdf' / profile['mounts']['urdf']
    roles = ('lidar', 'camera')

    def publish(context):
        models = {role + '_model': LaunchConfiguration(role + '_model').perform(context)
                  for role in roles}
        frames = [table[role][models[role + '_model']]['frame'] for role in roles]
        description = render(template, models, [*frames, 'imu_link'])
        return [Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='track_sensor_kit_state_publisher',
            parameters=[{'robot_description': ParameterValue(description, value_type=str)}],
            output='screen',
        )]

    arguments = [DeclareLaunchArgument(
        role + '_model', choices=profile['compatible'][role],
        default_value=os.environ.get('AETHER_' + role.upper() + '_MODEL', profile['defaults'][role]))
        for role in roles]
    return LaunchDescription([
        *arguments,
        OpaqueFunction(function=claim, args=['sensor_kit']),
        OpaqueFunction(function=publish),
    ])
