"""One RM3 driver plus optional measured TF. No gateway, routing or navigation startup."""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def validate_source(context):
    replay = LaunchConfiguration('replay_file').perform(context)
    if replay and (os.getenv('ROS_DOMAIN_ID') != '175' or
                   {i.name for i in Path('/sys/class/net').iterdir()} != {'lo'} or not Path(replay).is_file()):
        raise RuntimeError('MINI replay requires a trace, domain 175 and a loopback-only network')
    if not replay:
        import runpy
        config = runpy.run_path(str(get_package_share_path('ranger_mini_launch') / 'vehicle_config.py'))
        path = Path(LaunchConfiguration('config').perform(context))
        config['check_mini_readonly'](path)
    return []


def generate_launch_description():
    share = get_package_share_path
    root = share("ranger_mini_launch") / "robot_core"
    sdk = share("ranger_mini_sdk") / "launch/ranger_mini_sdk.launch.py"
    kit = share("ranger_mini_sensor_kit")
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=str(root / "config/devices/ranger_mini_sdk.yaml")),
        DeclareLaunchArgument("replay_file", default_value=""),
        DeclareLaunchArgument("with_sensors", default_value="false", choices=["true", "false"]),
        OpaqueFunction(function=validate_source),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(sdk)), launch_arguments={
            "config": LaunchConfiguration("config"),
            "replay_file": LaunchConfiguration("replay_file")}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(kit / "launch/ranger_mini_sensor_kit.launch.py")),
            condition=IfCondition(LaunchConfiguration("with_sensors"))),
    ])
