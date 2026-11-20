import asyncio
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration


def standby(context):
    if any(IfCondition(LaunchConfiguration(name)).evaluate(context)
           for name in ('enable_orbbec', 'enable_sensor_kit', 'enable_navigation')):
        return []
    future = asyncio.get_running_loop().create_future()
    context.add_completion_future(future)

    def stop(_context):
        if not future.done():
            future.set_result(None)

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=stop)])),
        LogInfo(msg='robot_core standby: devices and navigation disabled'),
    ]


def generate_launch_description():
    role = Path(__file__).resolve().parent
    return LaunchDescription([
        DeclareLaunchArgument(
            'enable_orbbec',
            default_value=EnvironmentVariable('ZKXS_ORBBEC_ENABLED', default_value='false'),
        ),
        DeclareLaunchArgument(
            'orbbec_serial',
            default_value=EnvironmentVariable('ZKXS_ORBBEC_SERIAL', default_value=''),
        ),
        DeclareLaunchArgument(
            'enable_sensor_kit',
            default_value=EnvironmentVariable('ZKXS_SENSOR_KIT_ENABLED', default_value='false'),
        ),
        DeclareLaunchArgument(
            'enable_navigation',
            default_value=EnvironmentVariable('ZKXS_NAVIGATION_ENABLED', default_value='false'),
        ),
        DeclareLaunchArgument(
            'map_topic',
            default_value=EnvironmentVariable('ZKXS_NAVIGATION_MAP_TOPIC', default_value='/map'),
        ),
        DeclareLaunchArgument(
            'map_file',
            default_value=EnvironmentVariable('ZKXS_NAVIGATION_MAP_FILE', default_value=''),
        ),
        OpaqueFunction(function=standby),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(role / 'launch/devices/orbbec.launch.py')),
            condition=IfCondition(LaunchConfiguration('enable_orbbec')),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(role / 'launch/devices/sensor_kit.launch.py')),
            condition=IfCondition(LaunchConfiguration('enable_sensor_kit')),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(role / 'launch/function/navigation.launch.py')),
            condition=IfCondition(LaunchConfiguration('enable_navigation')),
        ),
    ])
