"""Read-only deployment validation. Never import code from the mounted checkout."""
import ipaddress
import json
import math
from pathlib import Path
import re
import sys

import yaml


class StrictLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        result = super().construct_mapping(node, deep)
        if len(result) != len(node.value):
            raise ValueError(f'Duplicate YAML key near {node.start_mark}')
        return result


def mapping(path):
    try:
        with path.open(encoding='utf-8') as stream:
            data = yaml.load(stream, Loader=StrictLoader)
    except (yaml.YAMLError, ValueError) as exc:
        raise ValueError(f'{path}: invalid YAML: {exc}') from exc
    if not isinstance(data, dict) or not data:
        raise ValueError(f'{path}: missing YAML mapping')
    return data


def workspace(service):
    if (service['environment'].get('ZKXS_VEHICLE_TYPE') != 'track' or
            service['labels'].get('org.zkxs.launch-package') != 'track_launch'):
        raise ValueError('Expected ZKXS_VEHICLE_TYPE=track and package track_launch')
    return Path(next(v['source'] for v in service['volumes']
                     if v['target'] == '/workspace/zkxs')).resolve(strict=True)


def airy_address(core):
    path = workspace(core) / 'model/launch/track_launch/robot_core/config/devices/airy.yaml'
    data = mapping(path)
    try:
        cidr = data['host_network']['ipv4_cidr']
        bind = data['lidar'][0]['driver']['host_address']
        if not isinstance(cidr, str) or not re.fullmatch(r'[0-9.]+/[0-9]{1,2}', cidr):
            raise ValueError('expected IPv4/prefix')
        address = ipaddress.IPv4Interface(cidr)
        net, ip = address.network, address.ip
        if (net.prefixlen == 0 or ip.is_loopback or ip.is_multicast or ip.is_reserved or
                ip.is_link_local or int(ip) >> 24 == 0 or
                net.prefixlen < 31 and ip in (net.network_address, net.broadcast_address)):
            raise ValueError('expected a usable unicast host')
        if bind not in ('0.0.0.0', str(ip)):
            raise ValueError('host_address must be 0.0.0.0 or the same host IPv4 without prefix')
        return address
    except (KeyError, IndexError, TypeError, ValueError) as exc:
        raise ValueError(f'{path}: host_network.ipv4_cidr / lidar[0].driver.host_address: {exc}') from exc


def validate(services, installed=False):
    root = workspace(services['robot_core'])
    if root != workspace(services['vision']):
        raise ValueError('Both roles must use the same ZKXS_WORKTREE')
    if services['robot_core']['environment']['ZKXS_VEHICLE_ID'] != services['vision']['environment']['ZKXS_VEHICLE_ID']:
        raise ValueError('ZKXS_VEHICLE_ID mismatch')
    package = root / 'model/launch/track_launch'
    core = package / 'robot_core'
    config = core / 'config'
    path = config / 'startup.yaml'
    items = mapping(path).get('devices')
    devices = ('track_drive', 'lidar', 'orbbec', 'sensor_kit')
    if not isinstance(items, dict) or set(items) != set(devices):
        raise ValueError(f'{path}: expected devices {devices}')
    for name, entry in items.items():
        mode = entry.get('startup') if isinstance(entry, dict) else None
        if mode not in ('manual', 'auto', 'disabled'):
            raise ValueError(f'{path}: invalid devices.{name}.startup')
    capabilities = package / 'vision/config/capabilities.yaml'
    data = mapping(capabilities)
    vision = data.get('vision')
    if set(data) != {'vision'} or not isinstance(vision, dict) or set(vision) != {'allowed_features'}:
        raise ValueError(f'{capabilities}: expected only vision.allowed_features')
    ids = vision.get('allowed_features') if isinstance(vision, dict) else None
    if not isinstance(ids, list) or any(type(x) is not int or not 1 <= x <= 2147483647 for x in ids):
        raise ValueError(f'{capabilities}: vision.allowed_features requires a list of positive int32 IDs')
    airy_address(services['robot_core'])
    for name in ('orbbec', 'track_sdk'):
        mapping(config / 'devices' / (name + '.yaml'))
    for name in ('date_adapter', 'mola', 'mola_grid', 'mola-navigation-deskew', 'nav2',
                 'gateway', 'task_executor', 'velocity_arbiter'):
        path = config / 'function' / (name + '.yaml')
        if path.exists() or name not in ('gateway', 'task_executor', 'velocity_arbiter'):
            mapping(path)
    for name, distance in (('apriltag', 'stop'), ('qr', 'follow')):
        path = root / 'model/vision/zkxs_vision_control/config' / (name + '.yaml')
        data = mapping(path)
        section = data.get('/zkxs_vision_control')
        if (set(data) != {'/zkxs_vision_control'} or not isinstance(section, dict)
                or set(section) != {'ros__parameters'}):
            raise ValueError(f'{path}: expected /zkxs_vision_control.ros__parameters')
        params = section['ros__parameters']
        keys = {name + '_side_m', name + '_' + distance + '_m'}
        if (not isinstance(params, dict) or set(params) != keys or
                any(type(x) not in (float, int) or not math.isfinite(x) for x in params.values())):
            raise ValueError(f'{path}: expected finite numbers for {sorted(keys)}')
    for role in ('robot_core', 'vision'):
        defaults = root / 'docker' / role / 'colcon-defaults.yaml'
        if 'track_launch' not in mapping(defaults)['build']['packages-up-to']:
            raise ValueError(f'{defaults}: expected track_launch in packages-up-to')
        share = root / 'install' / role / 'track_launch/share/track_launch'
        for retired in ('track.launch.py', 'vision/launch/function/inference.launch.py',
                        'robot_core/launch/function/lidar_pipeline.launch.py'):
            old = share / retired
            if old.exists() or old.is_symlink():
                if installed:
                    raise ValueError(f'Rebuild before starting: obsolete {old}')
                print(f'[WARN] Obsolete {old} will be removed at build')
        if installed:
            for asset in (role + '/' + role + '.launch.py', 'robot_core/config/startup.yaml',
                          'vision/config/capabilities.yaml'):
                path = share / asset
                if not (path.is_file() or path.is_symlink()):
                    raise ValueError(f'Missing installed {path}')
    paths = [core / 'robot_core.launch.py', package / 'vision/vision.launch.py',
             root / 'docker/vehicle-package.sh', root / 'docker/run-launch.sh']
    for driver, entry in (('track_sdk', 'track_sdk.launch.py'), ('rslidar_sdk', 'start.py'),
                          ('rslidar_sdk', 'lidar_drive.launch.py'), ('orbbec_drive', 'orbbec_drive.launch.py')):
        paths.append(root / 'model/drivers' / driver / 'launch' / entry)
    paths.append(root / 'model/drivers/zkxs_device_launch/zkxs_device_launch/__init__.py')
    paths.extend(core / 'launch/devices' / (name + '.launch.py') for name in devices)
    paths.extend(core / 'launch/function' / (name + '.launch.py')
                 for name in ('date_adapter', 'navigation', 'mola', 'mola_grid'))
    paths.extend(config / 'function' / ('track_navigate_' + kind + '.xml')
                 for kind in ('to_pose', 'through_poses'))
    for path in paths:
        if not path.is_file():
            raise ValueError(f'Missing {path}')


def retired(environment):
    targets = {
        'ZKXS_AIRY_CONFIG': 'startup.yaml and devices/airy.yaml',
        'ZKXS_AIRY_HOST_CIDR': 'devices/airy.yaml host_network.ipv4_cidr',
        'ZKXS_TRACK_CONFIG': 'devices/track_sdk.yaml',
        'ZKXS_ORBBEC_ENABLED': 'startup.yaml devices.orbbec.startup',
        'ZKXS_SENSOR_KIT_ENABLED': 'startup.yaml devices.sensor_kit.startup',
        'ZKXS_ORBBEC_SERIAL': 'devices/orbbec.yaml serial_number',
        'ROBOT_ORBBEC_SERIAL': 'devices/orbbec.yaml serial_number',
        'ZKXS_APRILTAG_SIDE_M': 'zkxs_vision_control/config/apriltag.yaml',
        'ZKXS_QR_SIDE_M': 'zkxs_vision_control/config/qr.yaml',
        'ZKXS_GATEWAY_CONFIG': 'function/gateway.yaml',
        'ZKXS_TASK_EXECUTOR_CONFIG': 'function/task_executor.yaml',
    }
    for key, target in targets.items():
        if environment.get(key):
            print(f'[WARN] Ignoring retired {key}. Use {target}.', file=sys.stderr)


if __name__ == '__main__':
    retired(json.load(sys.stdin)['services']['retired']['environment'])
