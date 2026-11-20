from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = Path(__file__).resolve().parent
    actions = []
    for role in ('robot_core', 'vision'):
        switch = f'start_{role}'
        actions.append(DeclareLaunchArgument(switch, default_value='true'))
        actions.append(GroupAction(
            condition=IfCondition(LaunchConfiguration(switch)),
            actions=[IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(share / role / f'{role}.launch.py')),
            )],
        ))
    return LaunchDescription(actions)
