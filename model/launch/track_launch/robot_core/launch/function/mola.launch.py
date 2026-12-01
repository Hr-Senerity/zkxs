import json
import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_path
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import yaml


def native_dependency_environment():
    install = Path(get_package_prefix('mola_lidar_odometry')).parent
    dependencies = install / '_mola_deps'
    marker = dependencies / 'current'
    if not marker.is_file():
        return []
    key = marker.read_text(encoding='ascii').strip()
    if len(key) != 64 or any(c not in '0123456789abcdef' for c in key):
        raise RuntimeError('Invalid MOLA dependency lock marker')
    prefix = dependencies / key
    ros = prefix / 'opt/ros/jazzy'
    if not (prefix / '.zkxs-ready').is_file():
        raise RuntimeError(f'MOLA native dependencies are incomplete: {prefix}')
    libraries = [
        str(ros / 'lib'), str(ros / 'lib/aarch64-linux-gnu'),
        str(prefix / 'usr/lib/aarch64-linux-gnu'),
    ]
    existing_libraries = os.environ.get('LD_LIBRARY_PATH')
    if existing_libraries:
        libraries.append(existing_libraries)
    return [SetEnvironmentVariable('LD_LIBRARY_PATH', os.pathsep.join(libraries))]


def start_mola(context):
    config_path = Path(LaunchConfiguration('config_file').perform(context))
    with config_path.open(encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    identity = os.environ.get('ZKXS_GATEWAY_IDENTITY')
    startup = Path(identity) / 'p1-parameters.json' if identity else None
    if startup is not None and startup.is_file():
        with startup.open(encoding='utf-8') as stream:
            groups = json.load(stream)
        budget = groups.get('mola_gicp', {}).get('values', {})
        for key, variable in (
            ('max_icp_iterations', 'MOLA_MAX_ICP_ITERATIONS'),
            ('decimated_points_map', 'MOLA_DECIMATED_POINTS_MAP'),
            ('decimated_points_icp', 'MOLA_DECIMATED_POINTS_ICP'),
        ):
            if key in budget:
                config['environment'][variable] = budget[key]

    share = get_package_share_path('mola_lidar_odometry')
    arguments = {key: str(value) for key, value in config['launch_arguments'].items()}
    arguments.setdefault('mola_lo_pipeline', str(share / 'pipelines/lidar3d-gicp.yaml'))
    environment = [
        SetEnvironmentVariable(
            'MOLA_LO_BLOCK_DESKEW_EARLY',
            str(Path(__file__).resolve().parents[2] / 'config/function/mola-navigation-deskew.yaml'),
        ),
    ] + [
        SetEnvironmentVariable(key, str(value))
        for key, value in config['environment'].items()
    ]
    return [GroupAction([
        *native_dependency_environment(),
        *environment,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(share / 'ros2-launchs/ros2-lidar-odometry.launch.py')),
            launch_arguments=arguments.items(),
        ),
    ])]


def generate_launch_description():
    config = Path(__file__).resolve().parents[2] / 'config/function/mola.yaml'
    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file', default_value=str(config),
            description='MOLA launch arguments and pipeline environment for the track robot.',
        ),
        OpaqueFunction(function=start_mola),
    ])
