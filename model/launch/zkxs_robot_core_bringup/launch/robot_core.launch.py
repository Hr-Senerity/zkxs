import asyncio

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, LogError, LogInfo, OpaqueFunction,
    RegisterEventHandler, TimerAction,
)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.substitutions import EnvironmentVariable, LaunchConfiguration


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

    def start_camera(attempt):
        camera = ExecuteProcess(
            cmd=[
                "ros2", "launch", "orbbec_camera", "gemini345_lg.launch.py",
                "color_width:=640", "color_height:=480", "color_fps:=15", "color_format:=MJPG",
                "depth_width:=640", "depth_height:=480", "depth_fps:=15", "depth_format:=Y16",
            ],
            name="orbbec_launch",
            output="screen",
        )

        def on_exit(event, launch_context):
            if launch_context.is_shutdown:
                return []
            if attempt == 3:
                raise RuntimeError(
                    f"Orbbec launch exited (code {event.returncode}); all 2 retries exhausted"
                )
            return [
                LogError(msg=f"Orbbec launch exited (code {event.returncode}); retry {attempt}/2"),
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
        OpaqueFunction(function=start_core),
    ])
