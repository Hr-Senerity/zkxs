#!/usr/bin/env python3
"""只读采集 Linux DDS 环境。输出可保存为 JSON，用于实验前后对照。"""

import argparse
import datetime
import hashlib
import json
import os
from pathlib import Path
import platform
import re
import subprocess
import sys


ENV_NAMES = (
    "RMW_IMPLEMENTATION", "ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY",
    "ROS_AUTOMATIC_DISCOVERY_RANGE", "FASTRTPS_DEFAULT_PROFILES_FILE",
    "FASTDDS_DEFAULT_PROFILES_FILE", "FASTDDS_BUILTIN_TRANSPORTS",
    "RMW_FASTRTPS_USE_QOS_FROM_XML", "RMW_FASTRTPS_PUBLICATION_MODE",
    "ROS_DISABLE_LOANED_MESSAGES",
)
SYSCTL_NAMES = (
    "net.core.rmem_max", "net.core.rmem_default",
    "net.core.wmem_max", "net.core.wmem_default",
    "net.core.netdev_max_backlog", "net.ipv4.udp_rmem_min",
    "net.ipv4.udp_wmem_min", "net.ipv4.ipfrag_time",
    "net.ipv4.ipfrag_high_thresh",
)


def read_text(path):
    try:
        return Path(path).read_text().strip()
    except OSError as error:
        return {"error": str(error)}


def run_command(arguments):
    try:
        result = subprocess.run(
            arguments, capture_output=True, text=True, timeout=20, check=False)
        return {"exit_code": result.returncode,
                "stdout": result.stdout.strip(), "stderr": result.stderr.strip()}
    except (OSError, subprocess.TimeoutExpired) as error:
        return {"error": str(error)}


def selected_env(values):
    return {key: values[key] for key in ENV_NAMES if key in values}


def process_environment(pid):
    try:
        entries = Path(f"/proc/{pid}/environ").read_bytes().split(b"\0")
        values = {}
        for entry in entries:
            key, separator, value = entry.partition(b"=")
            if separator:
                values[key.decode(errors="replace")] = value.decode(errors="replace")
        return selected_env(values)
    except OSError as error:
        return {"error": str(error)}


def container_report(name):
    inspection = run_command(["docker", "inspect", "--type", "container", name])
    if inspection.get("exit_code") != 0:
        return {"name": name, "inspection": inspection}
    try:
        container = json.loads(inspection["stdout"])[0]
    except (ValueError, IndexError) as error:
        return {"name": name, "error": str(error)}
    config = container.get("Config", {})
    host = container.get("HostConfig", {})
    environment = dict(value.split("=", 1) for value in config.get("Env", []) if "=" in value)
    # 只输出 DDS 所需字段，避免带出容器内其它环境变量和完整启动命令。
    report = {
        "name": name, "running": container.get("State", {}).get("Running"),
        "image": config.get("Image"), "user": config.get("User"),
        "network_mode": host.get("NetworkMode"), "ipc_mode": host.get("IpcMode"),
        "shm_size": host.get("ShmSize"), "tmpfs": host.get("Tmpfs"),
        "environment": selected_env(environment),
        "mounts": [mount for mount in container.get("Mounts", [])
                   if mount.get("Destination") in ("/dev", "/dev/shm", "/etc/aether/fastdds")],
    }
    if report["running"]:
        # 固定只读命令。容器名称作为独立参数传入。
        probe = '''id
readlink /proc/self/ns/ipc
findmnt -T /dev/shm
df -B1 /dev/shm
stat -c '%d:%i %a %u:%g' /dev/shm
dpkg-query -W 'ros-jazzy-fastrtps' 'ros-jazzy-rmw-fastrtps-cpp' 2>/dev/null
for profile in "$FASTRTPS_DEFAULT_PROFILES_FILE" "$FASTDDS_DEFAULT_PROFILES_FILE"; do
  if [ -n "$profile" ]; then sha256sum "$profile"; fi
done
'''
        report["runtime_probe"] = run_command(["docker", "exec", name, "sh", "-c", probe])
    return report


def shm_snapshot(directory=Path("/dev/shm")):
    """Observed Fast DDS segments, not a count of active DomainParticipants."""
    segments = []
    try:
        fs = os.statvfs(directory)
        for path in directory.iterdir():
            if not re.fullmatch(r"fastrtps_[0-9a-fA-F]{16}", path.name):
                continue
            try:
                info = path.lstat()
            except FileNotFoundError:
                continue  # A participant can leave during sampling.
            segments.append({"name": path.name, "uid": info.st_uid,
                             "size_bytes": info.st_size, "allocated_bytes": info.st_blocks * 512})
        return {"free_bytes": fs.f_bavail * fs.f_frsize,
                "segment_file_count": len(segments),
                "allocated_bytes": sum(item["allocated_bytes"] for item in segments),
                "segments": sorted(segments, key=lambda item: item["name"])}
    except OSError as exc:
        return {"error": str(exc)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--container", action="append", default=[],
                        help="要核查的已有容器名，可重复指定")
    parser.add_argument("--pid", type=int, action="append", default=[],
                        help="宿主机视角的 ROS 进程 PID，采集实际进程环境，可重复指定")
    parser.add_argument("--profile", type=Path, help="核查一份 XML 的路径、大小和 SHA-256")
    parser.add_argument("--udp-port", type=int, action="append", default=[],
                        help="雷达 YAML 中的本机 UDP 接收端口，可重复指定；应在接收进程的网络命名空间运行")
    args = parser.parse_args()
    if any(not 1 <= port <= 65535 for port in args.udp_port):
        parser.error("UDP 端口范围为 1 到 65535")
    if platform.system() != "Linux":
        parser.exit(2, "请在 Jetson 或 Linux 虚拟机的宿主环境运行此脚本。\n")
    if any(pid <= 0 for pid in args.pid):
        parser.error("PID 必须大于零")
    report = {
        "time_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        "platform": platform.platform(), "architecture": platform.machine(),
        "environment": selected_env(os.environ),
        "sysctl": {name: read_text("/proc/sys/" + name.replace(".", "/"))
                   for name in SYSCTL_NAMES},
        "network_counters": {name: read_text("/proc/net/" + name)
                             for name in ("snmp", "netstat", "softnet_stat")},
        "interfaces": run_command(["ip", "-details", "link", "show"]),
        "shm_mount": run_command(["findmnt", "-T", "/dev/shm"]),
        "fastdds_shm": shm_snapshot(),
        "shm_usage": run_command(["df", "-B1", "/dev/shm"]),
        "compose_version": run_command(["docker", "compose", "version"]),
        "process_environment": {str(pid): process_environment(pid) for pid in args.pid},
        "containers": [container_report(name) for name in args.container],
    }
    if args.udp_port:
        report["udp_sockets"] = {
            str(port): run_command(["ss", "-uanme", "sport", "=", f":{port}"])
            for port in args.udp_port
        }
    if args.profile:
        try:
            contents = args.profile.read_bytes()
            report["profile"] = {"path": str(args.profile.resolve()), "bytes": len(contents),
                                 "sha256": hashlib.sha256(contents).hexdigest()}
        except OSError as error:
            report["profile"] = {"error": str(error)}
    print(json.dumps(report, ensure_ascii=False, indent=2))
    # 缺命令、权限不足等会保留在报告中。此退出码只表示采集程序完成。
    return 0


if __name__ == "__main__":
    sys.exit(main())
