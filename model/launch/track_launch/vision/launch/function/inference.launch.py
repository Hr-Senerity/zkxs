import asyncio

from launch import LaunchDescription
from launch.actions import LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown


def start_vision(context):
    # Future inference actions belong here, gated by fresh RGB and depth.
    # With no inference node installed, the launch service itself stays in standby.
    pending = asyncio.get_running_loop().create_future()
    context.add_completion_future(pending)

    def stop(_context):
        if not pending.done():
            pending.set_result(None)

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=stop)])),
        LogInfo(msg="vision standby: no AI node configured; waiting for shutdown"),
    ]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=start_vision)])
