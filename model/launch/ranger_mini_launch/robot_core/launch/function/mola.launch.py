import os
from pathlib import Path

from ament_index_python.packages import (
    PackageNotFoundError, get_package_prefix, get_package_share_path,
)
from launch import LaunchDescription
from aether_device_launch import claim_group, hardware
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
    share = get_package_share_path('mola_lidar_odometry')
    arguments = {key: str(value) for key, value in config['launch_arguments'].items()}
    hw = hardware(get_package_share_path('ranger_mini_launch'))
    if arguments.get('imu_topic_name') != hw['imu']['corrected'] or (
            arguments.get('lidar_topic_name') != hw['lidar']['filtered']):
        raise ValueError(f'{config_path}: MOLA sources do not match selected sensors')
    arguments.setdefault('mola_lo_pipeline', str(share / 'pipelines/lidar3d-gicp.yaml'))
    config_environment = {key: str(value) for key, value in config['environment'].items()}
    # Even a custom config_file must not reintroduce the optional identity TF.
    config_environment['MOLA_TF_FOOTPRINT_LINK'] = ''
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
            description='MOLA launch arguments and pipeline environment for Ranger Mini.',
        ),
        OpaqueFunction(function=claim_group, args=['mola']),
        OpaqueFunction(function=start_mola),
    ])
