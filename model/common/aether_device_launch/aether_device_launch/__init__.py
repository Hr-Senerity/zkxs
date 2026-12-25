"""One owner per vehicle and device, including standalone debug launches."""
import atexit
import fcntl
import json
import os
from pathlib import Path
import re
from threading import Lock
from time import monotonic
from uuid import uuid4

import yaml

DRIVES = ('track_drive', 'ranger_mini')
SENSORS = ('lidar', 'orbbec', 'sensor_kit')
DEVICES = DRIVES + SENSORS


SERVICES = ('gateway', 'task_executor', 'velocity_arbiter', 'vision',
            'mola', 'mola_grid', 'navigation', 'pointcloud_filter', 'airy_imu_adapter')


class StrictLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        result = super().construct_mapping(node, deep)
        if len(result) != len(node.value):
            raise ValueError(f'Duplicate YAML key at {node.start_mark}')
        return result


def hardware(package):
    """Resolve the same data as host preflight, from this ROS overlay only."""
    import runpy
    from ament_index_python.packages import get_package_share_path
    config = runpy.run_path(str(package / 'vehicle_config.py'))
    return config['resolve_hardware'](
        package, os.environ, get_package_share_path('aether_device_launch') / 'config/hardware.yaml',
        get_package_share_path('aether_vehicle_selection') / 'package.xml')


def policies(path):
    with open(path, encoding='utf-8') as stream:
        data = yaml.load(stream, Loader=StrictLoader)
    items = data.get('devices') if isinstance(data, dict) else None
    if not isinstance(items, dict) or not any(set(items) == {*SENSORS, drive} for drive in DRIVES):
        raise ValueError(f'{path}: expected {SENSORS} and one of {DRIVES}')
    result = {}
    for name, entry in items.items():
        mode = entry.get('startup') if isinstance(entry, dict) else None
        if mode not in ('manual', 'auto', 'disabled'):
            raise ValueError(f'{path}: invalid devices.{name}.startup')
        result[name] = mode
    return result


def enabled(path, name):
    policy = policies(path)
    if name not in policy:
        raise ValueError(f'{name} is not configured in {path}')
    if policy[name] == 'disabled':
        raise RuntimeError(f'{name} disabled in {path}')


def lock_path(device):
    vehicle = os.environ.get('AETHER_VEHICLE_ID', 'standalone')
    domain = os.environ.get('ROS_DOMAIN_ID', '0')
    if not re.fullmatch(r'[0-9]{1,3}', domain) or int(domain) > 232:
        raise ValueError('Invalid ROS_DOMAIN_ID')
    if device not in DEVICES + SERVICES or not re.fullmatch(r'[A-Za-z0-9_.-]{1,64}', vehicle):
        raise ValueError('Invalid device or vehicle id')
    folder = Path('/tmp') / f'aether-devices-{os.getuid()}'
    folder.mkdir(mode=0o700, exist_ok=True)
    if folder.is_symlink() or folder.stat().st_uid != os.getuid() or folder.stat().st_mode & 0o077:
        raise RuntimeError(f'Unsafe device lock directory {folder}')
    # Keep the original lock inode across upgrades and mixed launch overlays.
    lock_id = 'track_drive' if device in DRIVES else device
    return folder / f'{vehicle}.{int(domain)}.{lock_id}.lock'


class Owner:
    def __init__(self, device):
        self.session = uuid4().hex
        self.path = lock_path(device)
        # One immutable lock inode across UIDs in this container. Only the
        # deployed user reads/writes its private diagnostics directory.
        lock = Path('/tmp') / ('aether-' + self.path.name)
        flags = os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK
        try:
            fd = os.open(lock, flags | os.O_CREAT | os.O_EXCL, 0o444)
        except FileExistsError:
            fd = os.open(lock, flags)
        self.file = os.fdopen(fd, 'rb')
        try:
            fcntl.flock(self.file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            self.file.close()
            raise RuntimeError(
                f'{device} already running or shutting down ({self.path.stem})') from None
        self.guard = Lock()
        self.failed = False
        # OnShutdown runs before children drain. Retain ownership until launch exits.
        atexit.register(self.finish)
        self.report('STARTING')

    def report(self, detail):
        with self.guard:
            self._publish(detail)

    def _publish(self, detail):
        if self.failed:
            return
        temp = self.path.with_suffix('.tmp')
        temp.write_text(json.dumps([self.session, monotonic(), detail, os.getpid()]), encoding='utf-8')
        temp.replace(self.path.with_suffix('.json'))
        self.failed = detail.startswith('NOT_READY:')

    def finish(self):
        if not self.file.closed:
            try:
                self.report('STOPPED')
            finally:
                self.file.close()


def claim(context, device):
    Owner(device)
    return []


def _live_start(pid):
    # Field 22 distinguishes a surviving child from a recycled PID.
    try:
        fields = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
    except (FileNotFoundError, ProcessLookupError):
        return None
    return None if fields[0] in ('Z', 'X') else fields[19]


def claim_group(context, device):
    """Guard an entire business launch, including children left by a killed launcher."""
    from launch.actions import RegisterEventHandler
    from launch.event_handlers import OnProcessStart

    owner = Owner(device)
    record = owner.path.with_suffix('.children')
    if record.exists():
        for pid, start in json.loads(record.read_text()):
            if start == _live_start(pid):
                raise RuntimeError(f'{device} still has a running child (pid {pid})')
    children = []

    def remember(event, _context):
        start = _live_start(event.pid)
        if start is not None:
            children.append((event.pid, start))
            temp = record.with_suffix('.new')
            temp.write_text(json.dumps(children))
            temp.replace(record)
        return []

    return [RegisterEventHandler(OnProcessStart(on_start=remember))]


def lidar_detail(policy, since):
    if policy == 'disabled':
        return 'DISABLED'
    waiting = 'WAITING_MANUAL' if policy == 'manual' else 'STARTING: automatic launch'
    path = lock_path('lidar')
    try:
        _, stamp, detail, pid = json.loads(path.with_suffix('.json').read_text())
    except (FileNotFoundError, ValueError):
        return waiting
    # A reader must never acquire even a shared flock against a simultaneous start.
    if detail == 'STOPPED' or detail.startswith('NOT_READY:'):
        return waiting if stamp < since else detail
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return waiting if stamp < since else 'NOT_READY: device supervisor exited'
    if monotonic() - stamp > 2:
        return 'STALE: supervisor'
    return detail
