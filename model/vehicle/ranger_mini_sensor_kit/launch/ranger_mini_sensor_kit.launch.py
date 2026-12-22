from pathlib import Path
from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def start(context):
    text = Path(LaunchConfiguration("urdf").perform(context)).read_text(encoding="utf-8")
    if "RM3_UNMEASURED" in text:
        raise RuntimeError("No measured RM3 transforms. Pass a reviewed URDF using urdf:=/absolute/path/to/model.urdf.")
    actions = []
    try:
        from zkxs_device_launch import claim
    except ModuleNotFoundError as exc:
        if exc.name != "zkxs_device_launch":
            raise
    else:
        actions.append(OpaqueFunction(function=claim, args=["sensor_kit"]))
    actions.append(Node(package="robot_state_publisher", executable="robot_state_publisher",
                        name="ranger_mini_sensor_state_publisher",
                        parameters=[{"robot_description": ParameterValue(text, value_type=str)}],
                        output="screen"))
    return actions


def generate_launch_description():
    default = get_package_share_path("ranger_mini_sensor_kit") / "urdf/ranger_mini_sensor_kit.urdf"
    return LaunchDescription([DeclareLaunchArgument("urdf", default_value=str(default)),
                              OpaqueFunction(function=start)])
