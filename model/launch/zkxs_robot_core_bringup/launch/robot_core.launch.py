import asyncio

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, LogInfo, OpaqueFunction,
    RegisterEventHandler, TimerAction,
)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node


def start_core(context):
    enabled = LaunchConfiguration("enable_orbbec").perform(context).lower()
    if enabled not in {"true", "false"}:
        raise ValueError("enable_orbbec must be true or false")
    if enabled == "false":
        pending = asyncio.get_running_loop().create_future()
        context.add_completion_future(pending)

        def stop(_context):
            if not pending.done():
                pending.set_result(None)

        return [
            RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=stop)])),
            LogInfo(msg="robot_core standby: Orbbec disabled"),
        ]

    camera_parameters = {
        "uvc_backend": "v4l2",
        "enable_color": True,
        "color_width": 640,
        "color_height": 480,
        "color_fps": 15,
        "color_format": "MJPG",
        "enable_depth": True,
        "depth_width": 640,
        "depth_height": 480,
        "depth_fps": 15,
        "depth_format": "Y16",
        "depth_registration": True,
        "enable_frame_sync": True,
        "enable_point_cloud": True,
    }
    serial = LaunchConfiguration("orbbec_serial").perform(context)
    if serial:
        camera_parameters["serial_number"] = serial

    def start_camera(attempt):
        camera = Node(
            package="orbbec_camera",
            executable="orbbec_camera_node",
            name="camera",
            namespace="/camera",
            parameters=[camera_parameters],
            output="screen",
        )

        def on_exit(event, launch_context):
            if launch_context.is_shutdown:
                return []
            if attempt == 3:
                raise RuntimeError(
                    f"Orbbec driver PID {event.pid} exited (code {event.returncode}); "
                    "both retries exhausted"
                )
            return [
                LogInfo(
                    msg=f"Orbbec driver PID {event.pid} exited (code {event.returncode}); "
                    f"retry {attempt}/2 in 2 seconds"
                ),
                TimerAction(period=2.0, actions=start_camera(attempt + 1)),
            ]

        return [RegisterEventHandler(OnProcessExit(target_action=camera, on_exit=on_exit)), camera]

    return start_camera(1)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "enable_orbbec",
            default_value=EnvironmentVariable("ZKXS_ORBBEC_ENABLED", default_value="false"),
        ),
        DeclareLaunchArgument(
            "orbbec_serial",
            default_value=EnvironmentVariable("ZKXS_ORBBEC_SERIAL", default_value=""),
        ),
        OpaqueFunction(function=start_core),
    ])
