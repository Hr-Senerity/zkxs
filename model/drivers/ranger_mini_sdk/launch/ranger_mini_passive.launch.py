"""Read an already passive candleLight CAN interface. This launch never brings up a link."""

import re
import subprocess
from pathlib import Path


def passive_interface(root=Path("/sys/class/net"), inspect=None):
    candidates = []
    for net in root.glob("can*"):
        if not re.fullmatch(r"can[0-9]+", net.name):
            continue
        device = (net / "device").resolve()
        if (device / "driver").resolve().name != "gs_usb":
            continue
        vid, pid = [
            (device.parent / key).read_text().strip().lower() for key in ("idVendor", "idProduct")
        ]
        if (vid, pid) == ("1d50", "606f"):
            candidates.append(net.name)
    if len(candidates) != 1:
        raise RuntimeError(f"Expected exactly one RM3 candleLight gs_usb, got {candidates}")
    name = candidates[0]
    if inspect is None:
        info = subprocess.check_output(
            ["ip", "-details", "link", "show", "dev", name], text=True, timeout=3
        )
    else:
        info = inspect(name)
    flags = re.search(r"^\d+: " + re.escape(name) + r": <([^>]*)>", info)
    modes = re.search(r"\bcan <([^>]*)> state ERROR-ACTIVE\b", info)
    if (
        not flags
        or "UP" not in flags[1].split(",")
        or not modes
        or "LISTEN-ONLY" not in modes[1].split(",")
        or "LOOPBACK" in modes[1].split(",")
        or not re.search(r"\bbitrate\s+500000\b", info)
    ):
        raise RuntimeError(f"{name} must be UP, ERROR-ACTIVE, LISTEN-ONLY at 500000 bit/s")
    return name


def start(context):
    from ament_index_python.packages import get_package_share_path
    from launch_ros.actions import Node
    from aether_device_launch import claim

    device = passive_interface()
    cfg = get_package_share_path("ranger_mini_sdk") / "config/ranger_mini_sdk.yaml"
    actions = list(claim(context, "ranger_mini") or [])
    actions.append(
        Node(
            package="ranger_mini_sdk",
            executable="ranger_mini_sdk_node",
            output="screen",
            parameters=[
                str(cfg),
                {
                    "can_interface": device,
                    "enable_tx": False,
                    "vehicle_verified": False,
                    "calibration_verified": False,
                    "safety_verified": False,
                    "use_sim_time": False,
                },
            ],
        )
    )
    return actions


def generate_launch_description():
    from launch import LaunchDescription
    from launch.actions import OpaqueFunction

    return LaunchDescription([OpaqueFunction(function=start)])
