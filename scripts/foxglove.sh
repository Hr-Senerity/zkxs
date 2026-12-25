#!/usr/bin/env bash
# On-demand only. Never start a container or attach to a stopped service.
set -eo pipefail
if (( $# != 1 )) || [[ ! $1 =~ ^(start|stop|status)$ ]]; then
    echo 'Usage: bash scripts/foxglove.sh start|stop|status' >&2
    exit 2
fi
if [[ ! -f /.dockerenv ]]; then
    root=/opt/aether
    env_file=/etc/aether/robot-core.env
    connect_env=/etc/aether/connect-runtime.env
    source "$root/docker/deploy-compose.sh"
    select_dds_mode
    id=$(compose ps --status running -q robot_core)
    if [[ -z "$id" || "$id" == *$'\n'* ]]; then
        echo 'Expected exactly one running robot_core in the installed deployment.' >&2
        exit 1
    fi
    exec docker exec "$id" bash /workspace/aether/scripts/foxglove.sh "$1"
fi

if [[ $1 == start ]]; then
    source /opt/ros/jazzy/setup.bash
    source /workspace/aether/install/robot_core/setup.bash
    : "${ROS_DOMAIN_ID:?Missing Core domain}" "${FASTRTPS_DEFAULT_PROFILES_FILE:?Missing Core DDS profile}"
    [[ $RMW_IMPLEMENTATION == rmw_fastrtps_cpp && -r $FASTRTPS_DEFAULT_PROFILES_FILE ]] ||
        { echo 'Expected the deployed Core Fast DDS settings.' >&2; exit 1; }
fi
# Serialize concurrent commands inside this container. The bridge does not
# inherit the lock, a console, stdin or the Docker exec session.
umask 077
state=/tmp/aether-foxglove-$UID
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
root = Path('/workspace/aether')
installed = root / 'install/robot_core/foxglove_bridge/lib/foxglove_bridge'
built = root / 'build/robot_core/foxglove_bridge'
binary = installed / 'foxglove_bridge'
marker = 'aether-foxglove-readonly'
version = 'aether-readonly-1/3.6.3/0.30.2'
libraries = ('libaether_foxglove_readonly.so', 'libaether_foxglove_sdk.so')


def verify_files():
    import hashlib
    directory = binary.resolve().parent
    if directory not in (installed, built):
        raise SystemExit('Unexpected read-only bridge directory')
    def checked(name):
        item = installed / name
        if not item.is_file() or item.resolve() != directory / name:
            raise SystemExit(f'Missing or misplaced {name}; rebuild the Core workspace.')
        return item
    expected = ''.join(hashlib.sha256(checked(name).read_bytes()).hexdigest() + '  ' + name + '\n'
                       for name in (binary.name, *libraries))
    if checked('bridge.sha256').read_text() != expected:
        raise SystemExit('Read-only bridge build checksum mismatch')
    if not os.access(binary, os.X_OK):
        raise SystemExit('Read-only bridge is not executable')


def verify_linkage():
    verify_files()
    if os.getenv('LD_PRELOAD') or os.getenv('LD_AUDIT'):
        raise SystemExit('Unexpected dynamic loader override')
    links = subprocess.check_output(['ldd', binary], text=True)
    if 'not found' in links:
        raise SystemExit('Incomplete read-only bridge dependencies')
    for name in libraries:
        paths = [line.split()[2] for line in links.splitlines() if line.strip().startswith(name + ' => ')]
        if len(paths) != 1 or Path(paths[0]).resolve() != (installed / name).resolve():
            raise SystemExit(f'Wrong read-only bridge library: {name}')
    if subprocess.check_output([binary, '--build-id'], text=True).strip() != version:
        raise SystemExit('Incompatible read-only bridge build')


def verify_loaded(pid):
    verify_files()
    maps = Path(f'/proc/{pid}/maps').read_text().splitlines()
    for name in (binary.name, *libraries):
        path = (installed / name).resolve()
        info = path.stat()
        if not any(line.endswith(' ' + str(path)) and int(line.split()[4]) == info.st_ino
                   for line in maps):
            raise SystemExit(f'Bridge is not running the installed {name}')


def running():
    for proc in Path('/proc').glob('[0-9]*'):
        try:
            if (proc / 'cmdline').read_bytes().split(b'\0', 1)[0] != marker.encode():
                continue
            pid = int(proc.name)
            handle = os.pidfd_open(pid)
            if os.readlink(proc / 'exe').removesuffix(' (deleted)') in (
                    str(binary), str(built / binary.name), '/opt/aether/foxglove/foxglove_bridge') and (proc / 'cmdline').read_bytes().startswith(marker.encode() + b'\0'):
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
    verify_loaded(current[0])
    print(f'Foxglove running pid={current[0]} ws://127.0.0.1:8765')
elif listeners():
    raise SystemExit('TCP 8765 is occupied by another process.')
elif action == 'status':
    print('Foxglove stopped')
else:
    verify_linkage()
    args = [marker]
    log = state / 'bridge.log'
    with log.open('w') as output:
        child = subprocess.Popen(args, executable=binary, start_new_session=True,
                                 stdin=subprocess.DEVNULL, stdout=output, stderr=output)
    for _ in range(100):
        if child.poll() is not None:
            break
        if ready(child.pid):
            try:
                verify_loaded(child.pid)
            except BaseException:
                stop(os.pidfd_open(child.pid))
                raise
            print(f'Foxglove running pid={child.pid} ws://127.0.0.1:8765 version={version}')
            sys.exit(0)
        time.sleep(0.1)
    if child.poll() is None:
        stop(os.pidfd_open(child.pid))
    raise SystemExit(f'Failed to start read-only bridge. See {log}')
PY
