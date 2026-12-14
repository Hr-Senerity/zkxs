#!/usr/bin/env bash
# On-demand only. Never start a container or attach to a stopped service.
set -eo pipefail
if (( $# != 1 )) || [[ ! $1 =~ ^(start|stop|status)$ ]]; then
    echo 'Usage: bash scripts/foxglove.sh start|stop|status' >&2
    exit 2
fi
if [[ ! -f /.dockerenv ]]; then
    root=/opt/zkxs
    env_file=/etc/zkxs/robot-core.env
    connect_env=/etc/zkxs/connect-runtime.env
    source "$root/docker/deploy-compose.sh"
    select_dds_mode
    id=$(compose ps --status running -q robot_core)
    if [[ -z "$id" || "$id" == *$'\n'* ]]; then
        echo 'Expected exactly one running robot_core in the installed deployment.' >&2
        exit 1
    fi
    exec docker exec "$id" bash /workspace/zkxs/scripts/foxglove.sh "$1"
fi

if [[ $1 == start ]]; then
    source /opt/ros/jazzy/setup.bash
    source /workspace/zkxs/install/robot_core/setup.bash
    : "${ROS_DOMAIN_ID:?Missing Core domain}" "${FASTRTPS_DEFAULT_PROFILES_FILE:?Missing Core DDS profile}"
    [[ $RMW_IMPLEMENTATION == rmw_fastrtps_cpp && -r $FASTRTPS_DEFAULT_PROFILES_FILE ]] ||
        { echo 'Expected the deployed Core Fast DDS settings.' >&2; exit 1; }
fi
# Serialize concurrent commands inside this container. The bridge does not
# inherit the lock, a console, stdin or the Docker exec session.
umask 077
state=/tmp/zkxs-foxglove-$UID
mkdir -p "$state"
[[ -O "$state" && ! -L "$state" ]] || exit 1
exec python3 - "$1" "$state" <<'PY'
import fcntl
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import time

action, state = sys.argv[1], Path(sys.argv[2])
lock = (state / 'lock').open('a')
fcntl.flock(lock, fcntl.LOCK_EX)
binary = '/opt/zkxs/foxglove/foxglove_bridge'
marker = 'zkxs-foxglove-readonly'
topics = (
    '/camera/color/image_raw/compressed',
    '/rslidar_points_filtered', '/lidar_odometry/deskewed_scan_points',
    '/rslidar_imu_data_corrected', '/state_estimation/pose',
    '/plan', '/local_plan', '/global_costmap/costmap', '/local_costmap/costmap',
    '/odom', '/track_sdk/imu', '/map', '/tf', '/tf_static', '/diagnostics',
)

def running():
    for proc in Path('/proc').glob('[0-9]*'):
        try:
            if (proc / 'cmdline').read_bytes().split(b'\0', 1)[0] != marker.encode():
                continue
            pid = int(proc.name)
            handle = os.pidfd_open(pid)
            if os.readlink(proc / 'exe') == binary and (proc / 'cmdline').read_bytes().startswith(marker.encode() + b'\0'):
                return pid, handle
            os.close(handle)
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
    return None

def listeners():
    result = {}
    for table in ('tcp', 'tcp6'):
        path = Path('/proc/net') / table
        if path.exists():
            for row in path.read_text().splitlines()[1:]:
                fields = row.split()
                if fields[3] == '0A' and fields[1].endswith(':223D'):  # TCP 8765
                    result[fields[9]] = fields[1]
    return result

def ready(pid):
    sockets = listeners()
    if list(sockets.values()) != ['0100007F:223D']:
        return False
    target = 'socket:[' + next(iter(sockets)) + ']'
    for fd in Path(f'/proc/{pid}/fd').glob('*'):
        try:
            if os.readlink(fd) == target:
                return True
        except FileNotFoundError:
            continue
    return False

def stop(handle):
    try:
        signal.pidfd_send_signal(handle, signal.SIGINT)
    except ProcessLookupError:
        return
    if not select.select([handle], [], [], 8)[0]:
        raise SystemExit('Bridge did not stop in 8s; inspect its log.')

current = running()
if action == 'stop':
    if current:
        stop(current[1])
    print('Foxglove stopped')
elif current:
    if not ready(current[0]):
        raise SystemExit('Bridge process exists without an exclusive loopback listener. Stop it first.')
    print(f'Foxglove running pid={current[0]} ws://127.0.0.1:8765')
elif listeners():
    raise SystemExit('TCP 8765 is occupied by another process.')
elif action == 'status':
    print('Foxglove stopped')
else:
    if not os.access(binary, os.X_OK):
        raise SystemExit('Missing strict bridge. Rebuild the Core image with scripts/deploy.sh --build-images robot_core.')
    version = subprocess.check_output(['dpkg-query', '-W', '-f=${Version}', 'ros-jazzy-foxglove-bridge'], text=True)
    if not version.startswith('3.6.3-'):
        raise SystemExit(f'Unverified Foxglove version {version}. Revalidate the read-only profile first.')
    args = [marker, '--ros-args', '--log-level', 'warn']
    for param in (
        'address:=127.0.0.1', 'port:=8765', 'capabilities:=[connectionGraph]',
        'remote_access:=false', 'sysinfo:=false', 'publish_client_count:=false',
        'include_hidden:=false', 'num_threads:=2',
        'topic_whitelist:=[' + ','.join(f"'^{topic}$'" for topic in topics) + ']',
        "client_topic_whitelist:=['(?!)']", "service_whitelist:=['(?!)']",
        "param_whitelist:=['(?!)']", "asset_uri_allowlist:=['(?!)']",
        "video_transcode_topic_denylist:=['.*']", "point_cloud_compression_topic_denylist:=['.*']",
    ):
        args.extend(['-p', param])
    log = state / 'bridge.log'
    with log.open('w') as output:
        child = subprocess.Popen(args, executable=binary, start_new_session=True,
                                 stdin=subprocess.DEVNULL, stdout=output, stderr=output)
    for _ in range(100):
        if child.poll() is not None:
            break
        if ready(child.pid):
            print(f'Foxglove running pid={child.pid} ws://127.0.0.1:8765 version={version}')
            sys.exit(0)
        time.sleep(0.1)
    if child.poll() is None:
        stop(os.pidfd_open(child.pid))
    raise SystemExit(f'Failed to start read-only bridge. See {log}')
PY
