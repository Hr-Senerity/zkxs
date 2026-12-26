"""Run after sourcing Vision setup in an isolated localhost-only ROS domain."""

import os
import shutil
import signal
import subprocess
import tempfile
import time
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from rclpy.node import Node
from aether_task_executor.msg import VisionCommand, VisionEndpoint


PACKAGE = "ranger_mini_launch" if os.getenv("AETHER_VEHICLE_TYPE") == "ranger_mini" else "track_launch"


def verify(root, name, contents, expected, tag="0.05", qr="0.0", follow="0.60", direct=False,
           active_input=None, aligned=True):
    vehicle = root / "share" / PACKAGE / "vision"
    config = root / "share/aether_vision_control/config"
    caps = vehicle / "config/capabilities.yaml"
    if name not in ("installed", "mini-installed"):
        if contents is None:
            caps.unlink(missing_ok=True)
        else:
            caps.write_text(contents)
        for key, side, distance in (("apriltag", tag, "stop"), ("qr", qr, "follow")):
            metres = follow if key == "qr" else "0.60"
            (config / f"{key}.yaml").write_text(
                f"/aether_vision_control:\n  ros__parameters:\n    {key}_side_m: {side}\n"
                f"    {key}_{distance}_m: {metres}\n")
    node = Node("capability_test")
    statuses = []
    node.create_subscription(VisionEndpoint, "/vision/control/status", statuses.append, 1)
    pub = node.create_publisher(VisionCommand, "/vision/control/command", 1)
    command = ["ros2", "launch", PACKAGE, "vision.launch.py"]
    if active_input == "mjpg":
        command.append("color_input:=mjpg")
    if direct:
        command = [str(root / "lib/aether_vision_control/vision_control_node"), "--ros-args",
                   "-p", "vehicle_id:=vision-test", "-p", "qr_side_m:=0.0", "-p", "qr_follow_m:=0.60"]
    process = subprocess.Popen(command, start_new_session=True)

    def wait(predicate, send=None):
        deadline = time.monotonic() + 6
        while not predicate():
            assert process.poll() is None and time.monotonic() < deadline, (name, statuses[-1:])
            if send:
                send.stamp = node.get_clock().now().to_msg()
                pub.publish(send)
            rclpy.spin_once(node, timeout_sec=0.04)

    try:
        wait(lambda: len(statuses) >= 3)
        assert node.get_node_names().count("aether_vision_control") == 1
        if name == "installed":
            dump = subprocess.check_output(
                ["ros2", "param", "dump", "/aether_vision_control"], text=True, timeout=10)
            values = yaml.safe_load(dump)["/aether_vision_control"]["ros__parameters"]
            assert values["vision"]["allowed_features"] == [1, 2], values
            for key, target in (("apriltag_side_m", 0.05), ("apriltag_stop_m", 0.60),
                                ("qr_side_m", 0.0), ("qr_follow_m", 0.60)):
                assert values[key] == target, values
                print(key, values[key])
            assert statuses[-1].status == VisionEndpoint.STOPPED
        if name == "qr":
            def param(action, *args):
                return subprocess.run(["ros2", "param", action, "/aether_vision_control",
                                       "vision.allowed_features", *args],
                                      capture_output=True, text=True, timeout=8)
            result = param("set", "[1, 2]")
            print(result.stdout, result.stderr)
            assert "read-only" in (result.stdout + result.stderr).lower()
            assert "[2]" in param("get").stdout
        checks = [
            (1, 0, VisionEndpoint.STOPPED),
            (2, 1 if 1 not in expected else 99, VisionEndpoint.FAILED),
            (3, 0, VisionEndpoint.STOPPED),
        ]
        if name == "mini-installed":
            checks.extend([(4, 2, VisionEndpoint.FAILED), (5, 0, VisionEndpoint.STOPPED)])
        for generation, feature, state in checks:
            request = VisionCommand(vehicle_id="vision-test", controller_id="fixture",
                                    generation=generation, vision_id=feature)
            wait(lambda: statuses[-1].generation == generation, request)
            assert statuses[-1].status == state
            assert not statuses[-1].input_locked
            for topic in ("/camera/color/nv12/frame", "/camera/color/image_raw", "/camera/color/image_raw/compressed",
                          "/camera/depth/image_raw",
                          "/camera/color/camera_info"):
                assert node.count_subscribers(topic) == 0
        if active_input:
            # Check the real launch selection and graph without authorizing motion.
            colors = {"nv12": "/camera/color/nv12/frame", "raw": "/camera/color/image_raw",
                      "mjpg": "/camera/color/image_raw/compressed"}
            info = "/camera/color/camera_info"
            depth = "/camera/depth/image_raw"
            topics = set(colors.values()) | {info, depth}
            selected = {colors[active_input], info}
            if aligned:
                selected.add(depth)

            def observed():
                return {topic for topic in topics if node.count_subscribers(topic)}

            for generation, feature in ((4, expected[-1]), (5, 0)):
                request = VisionCommand(vehicle_id="vision-test", controller_id="fixture",
                                        generation=generation, vision_id=feature)
                wait(lambda: statuses[-1].generation == generation and
                     observed() == (selected if feature else set()), request)
                assert statuses[-1].status == (VisionEndpoint.READY if feature else VisionEndpoint.STOPPED)
                assert node.count_publishers("/vision/results/frame") == int(active_input == "nv12")
                print(name, generation, sorted(observed()), flush=True)
        assert all(list(msg.available_vision_ids) == expected for msg in statuses), statuses[-1]
        print("PASS", name, expected, flush=True)
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
        process.wait(timeout=8)
        node.destroy_node()


def main():
    assert os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") == "LOCALHOST"
    os.environ["AETHER_VEHICLE_ID"] = "vision-test"
    rclpy.init()
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        index = root / "share/ament_index/resource_index/packages"
        index.mkdir(parents=True)
        for pkg, folder in ((PACKAGE, "vision"), ("aether_vision_control", "config")):
            (index / pkg).touch()
            shutil.copytree(Path(get_package_share_directory(pkg)) / folder,
                            root / "share" / pkg / folder)
        installed = Path(get_package_share_directory(PACKAGE))
        shadow = root / "share" / PACKAGE
        shutil.copytree(installed / "robot_core", shadow / "robot_core")
        for asset in ("package.xml", "vehicle_config.py"):
            shutil.copyfile(installed / asset, shadow / asset)
        (index / "aether_device_launch").touch()
        device = "aether_device_launch"
        shutil.copytree(Path(get_package_share_directory(device)) / "config", root / "share" / device / "config")
        table = root / "share" / device / "config/hardware.yaml"
        (root / "lib").symlink_to(Path(get_package_prefix("aether_vision_control")) / "lib")
        os.environ["AMENT_PREFIX_PATH"] = tmp + ":" + os.environ["AMENT_PREFIX_PATH"]
        prefix = "vision:\n  allowed_features: "
        both = prefix + "[1, 2]"
        if PACKAGE == "ranger_mini_launch":
            caps = shadow / "vision/config/capabilities.yaml"
            assert yaml.safe_load(caps.read_text())["vision"]["allowed_features"] == [1, 2]
            verify(root, "mini-installed", None, [])
            # Temporary installed copies only. No driver, CAN, TF or speed authorization.
            catalog = yaml.safe_load(table.read_text())
            catalog["profiles"]["ranger_mini"]["mounts"]["camera_mount"] = True
            table.write_text(yaml.safe_dump(catalog))
            startup = shadow / "robot_core/config/startup.yaml"
            devices = yaml.safe_load(startup.read_text())
            devices["devices"]["orbbec"]["startup"] = "manual"
            startup.write_text(yaml.safe_dump(devices))
            camera = shadow / "robot_core/config/devices/orbbec.yaml"
            profile = yaml.safe_load(camera.read_text())
            settings = profile["/camera/camera"]["ros__parameters"]
            settings.update(enable_color=True, publish_tf=True)
            camera.write_text(yaml.safe_dump(profile))
            verify(root, "mini-color", both, [1], active_input="raw", aligned=False)
            settings.update(enable_depth=True, depth_registration=True, depth_format="Y16",
                            depth_width=640, depth_height=480,
                            enable_depth_scale=True, enable_frame_sync=True, align_mode="HW",
                            align_target_stream="COLOR", frame_aggregate_mode="full_frame",
                            color_fps=30, depth_fps=30)
            camera.write_text(yaml.safe_dump(profile))
            verify(root, "mini-aligned", both, [1, 2], active_input="raw")
            catalog["compute"]["orin_nx"]["allowed_features"] = [2]
            table.write_text(yaml.safe_dump(catalog))
            verify(root, "mini-platform", both, [2])
            rclpy.shutdown()
            return
        verify(root, "installed", None, [1, 2], active_input="nv12")
        verify(root, "both", both, [1, 2])
        catalog = yaml.safe_load(table.read_text())
        for features in ([1], [2], []):
            catalog["compute"]["orin_nx"]["allowed_features"] = features
            table.write_text(yaml.safe_dump(catalog))
            verify(root, f"compute-{features}", both, features)
        catalog["compute"]["orin_nx"]["allowed_features"] = [1, 2]
        table.write_text(yaml.safe_dump(catalog))
        startup = shadow / "robot_core/config/startup.yaml"
        original = startup.read_text()
        devices = yaml.safe_load(original)
        devices["devices"]["orbbec"]["startup"] = "disabled"
        startup.write_text(yaml.safe_dump(devices))
        verify(root, "camera-disabled", both, [])
        startup.write_text(original)
        camera = shadow / "robot_core/config/devices/orbbec.yaml"
        original = camera.read_text()
        camera.write_text(original.replace("depth_registration: true", "depth_registration: false"))
        verify(root, "no-registered-depth", both, [1])
        verify(root, "known-size-qr", both, [1, 2], qr="0.05", active_input="nv12", aligned=False)
        fallback = yaml.safe_load(original)
        fallback["/camera/camera"]["ros__parameters"].update(
            enable_nv12_pool=False, color_format="MJPG", align_mode="SW")
        camera.write_text(yaml.safe_dump(fallback))
        verify(root, "pool-off-default", both, [1, 2], active_input="raw")
        verify(root, "pool-off-jpeg", both, [1, 2], active_input="mjpg")
        fallback["/camera/camera"]["ros__parameters"]["publish_tf"] = False
        camera.write_text(yaml.safe_dump(fallback))
        verify(root, "camera-no-tf", both, [])
        camera.write_text(original)
        verify(root, "qr", prefix + "[2]", [2])
        verify(root, "empty", prefix + "[]", [])
        verify(root, "unknown", prefix + "[2, 99]", [2])
        verify(root, "max-id", prefix + "[2, 2147483647]", [2])
        verify(root, "missing", None, [])
        verify(root, "missing-field", "vision: {}", [])
        verify(root, "duplicate", both + "\n  allowed_features: [2]", [])
        for invalid in ("true", "0", "-1", "2147483648", "2.0", "'1'"):
            verify(root, invalid, prefix + f"[2, {invalid}]", [])
        verify(root, "zero-tag", both, [2], tag="0.0")
        verify(root, "invalid-tag", both, [2], tag="2.1")
        verify(root, "invalid-qr", both, [1], qr="-0.1")
        verify(root, "nan-qr", both, [1], qr=".nan")
        verify(root, "distance-low", both, [1], follow="0.249")
        verify(root, "distance-high", both, [1], follow="3.01")
        verify(root, "invalid-yaml", prefix + "[2,", [])
        verify(root, "direct-no-list", both, [], direct=True)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
