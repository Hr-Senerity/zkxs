"""One RM3 driver plus optional measured TF. No gateway, routing or navigation startup."""
from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_path
    root = share("ranger_mini_launch") / "robot_core"
    sdk = share("ranger_mini_sdk") / "launch/ranger_mini_sdk.launch.py"
    kit = share("ranger_mini_sensor_kit")
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=str(root / "config/devices/ranger_mini_sdk.yaml")),
        DeclareLaunchArgument("replay_file", default_value=""),
        DeclareLaunchArgument("with_sensors", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("urdf", default_value=str(kit / "urdf/ranger_mini_sensor_kit.urdf")),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(sdk)), launch_arguments={
            "config": LaunchConfiguration("config"),
            "replay_file": LaunchConfiguration("replay_file")}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(kit / "launch/ranger_mini_sensor_kit.launch.py")),
            launch_arguments={"urdf": LaunchConfiguration("urdf")}.items(),
            condition=IfCondition(LaunchConfiguration("with_sensors"))),
    ])
