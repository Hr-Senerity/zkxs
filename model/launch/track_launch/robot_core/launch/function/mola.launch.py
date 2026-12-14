import json
import os
from pathlib import Path

from ament_index_python.packages import (
    PackageNotFoundError, get_package_prefix, get_package_share_path,
)
from launch import LaunchDescription
from zkxs_device_launch import claim_group
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import yaml


def fastdds_preload_environment(config_environment):
    implementation = config_environment.get(
        'RMW_IMPLEMENTATION', os.environ.get('RMW_IMPLEMENTATION', ''),
    ) or 'rmw_fastrtps_cpp'
    if implementation not in ('rmw_fastrtps_cpp', 'rmw_fastrtps_dynamic_cpp'):
        return []
    try:
        library = Path(get_package_prefix(implementation)) / 'lib' / 'libfastrtps.so'
    except PackageNotFoundError as exc:
        raise RuntimeError(f'MOLA requires the Fast DDS RMW package: {implementation}') from exc
    if not library.is_file() or not os.access(library, os.R_OK):
        raise RuntimeError(f'MOLA cannot read the Fast DDS preload library: {library}')

    # Initialize Fast DDS before mola-cli loads the BridgeROS2 plugin.
    preload = config_environment.get('LD_PRELOAD', os.environ.get('LD_PRELOAD', ''))
    entries = preload.replace(os.pathsep, ' ').split()
    if library.name in entries:
        entries = [str(library) if entry == library.name else entry for entry in entries]
        entries = list(dict.fromkeys(entries))
    elif str(library) in entries:
        return []
    else:
        entries.append(str(library))
    return [SetEnvironmentVariable('LD_PRELOAD', os.pathsep.join(entries))]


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
    config_environment = {key: str(value) for key, value in config['environment'].items()}
    environment = [
        SetEnvironmentVariable(
            'MOLA_LO_BLOCK_DESKEW_EARLY',
            str(Path(__file__).resolve().parents[2] / 'config/function/mola-navigation-deskew.yaml'),
        ),
    ] + [
        SetEnvironmentVariable(key, value) for key, value in config_environment.items()
    ]
    return [GroupAction([
        *environment,
        *fastdds_preload_environment(config_environment),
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
        OpaqueFunction(function=claim_group, args=['mola']),
        OpaqueFunction(function=start_mola),
    ])
