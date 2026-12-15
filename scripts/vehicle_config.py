"""Read-only deployment validation. Never import code from the mounted checkout."""
import ipaddress
import json
import math
import os
import xml.etree.ElementTree as ET
from pathlib import Path
import re
import sys

import yaml


class StrictLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        result = super().construct_mapping(node, deep)
        if len(result) != len(node.value):
            seen = set()
            for key, _ in node.value:
                if key.value in seen:
                    raise ValueError(f'duplicate {key.value} at {key.start_mark}')
                seen.add(key.value)
            raise ValueError(f'Unexpected YAML merge near {node.start_mark}')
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


def vehicle_package(root, kind):
    launch = root / 'model/launch'
    registry = launch / 'zkxs_vehicle_selection/package.xml'
    table = {}
    default = None
    try:
        for dep in ET.parse(registry).findall('exec_depend'):
            match = re.fullmatch(
                r"\$ZKXS_VEHICLE_TYPE == '([a-z][a-z0-9_]*)'( or \$ZKXS_VEHICLE_TYPE == '')?",
                dep.get('condition', ''))
            package = dep.text or ''
            if not match or not re.fullmatch('[a-z][a-z0-9_]*', package):
                raise ValueError(f'{registry}: invalid vehicle dependency {package}')
            key, fallback = match.groups()
            if key in table or package in table.values() or (fallback and default):
                raise ValueError(f'{registry}: duplicate vehicle entry {key}')
            table[key] = package
            if fallback:
                default = key
        if not default:
            raise ValueError(f'{registry}: missing default vehicle')
        selected = table.get(default if kind is None else kind)
        if not selected:
            raise ValueError(f'{registry}: unsupported ZKXS_VEHICLE_TYPE={kind!r}')
        manifest = launch / selected / 'package.xml'
        if ET.parse(manifest).findtext('name') != selected:
            raise ValueError(f'{manifest}: expected package {selected}')
        return selected
    except ET.ParseError as exc:
        raise ValueError(f'Invalid vehicle manifest: {exc}') from exc


def business_parameters(path):
    data = mapping(path)
    schema = {
        'shared': {'enable_map_management', 'enable_follow_path', 'enable_fleet_follow'},
        'vehicle_gateway': {'enable_map_bundle_transfer', 'enable_media_preview'},
        'task_executor': {'enable_teleop', 'enable_localization_mode_control',
                          'enable_business_process_control'},
        'velocity_arbiter': set(),
    }

    def check_keys(section, values, required):
        if not isinstance(values, dict) or set(values) != set(required):
            diff = set(values) ^ set(required) if isinstance(values, dict) else set(required)
            raise ValueError(f'{path}: {section} expected mapping, missing or unexpected {diff}')

    check_keys('business', data, schema)
    if isinstance(data['vehicle_gateway'], dict):
        data['vehicle_gateway'].setdefault('enable_media_preview', False)
    for section, keys in schema.items():
        if keys:
            check_keys(section, data[section], keys)
            for key in keys:
                if type(data[section][key]) is not bool:
                    raise ValueError(f'{path}: {section}.{key} expected boolean')
    if data['vehicle_gateway']['enable_media_preview']:
        camera = path.parent.parent / 'devices/orbbec.yaml'
        cfg = mapping(camera).get('/camera/camera', {})
        opts = cfg.get('ros__parameters') if isinstance(cfg, dict) else None
        if not isinstance(opts, dict):
            raise ValueError(f'{camera}: missing camera parameters')
        socket = opts.get('nv12_socket', '/run/zkxs-camera/nv12.sock')
        enabled = opts.get('enable_nv12_pool', False)
        if type(enabled) is not bool or not isinstance(socket, str) or not socket.startswith('/'):
            raise ValueError(f'{camera}: invalid enable_nv12_pool or nv12_socket')
        data['vehicle_gateway'].update(nv12_socket=socket, enable_nv12_preview=enabled)
    limits = data['velocity_arbiter']
    if not isinstance(limits, dict):
        raise ValueError(f'{path}: velocity_arbiter expected mapping')
    for key, value in limits.items():
        valid = key == 'stop_dwell_ms' and type(value) is int and 0 < value <= 2147483647
        if not valid:
            raise ValueError(f'{path}: invalid velocity_arbiter.{key} or value type')
    return {name: {**data['shared'], **data[name]} for name in ('vehicle_gateway', 'task_executor')} | {
        'velocity_arbiter': limits}


def role_package(service):
    return vehicle_package(workspace(service), service['environment']['ZKXS_VEHICLE_TYPE'])


def workspace(service):
    return Path(next(v['source'] for v in service['volumes']
                     if v['target'] == '/workspace/zkxs')).resolve(strict=True)


def airy_address(core):
    path = workspace(core) / 'model/launch' / role_package(core) / 'robot_core/config/devices/airy.yaml'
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


def behavior_trees(path, package):
    navigator = mapping(path).get('bt_navigator')
    params = navigator.get('ros__parameters') if isinstance(navigator, dict) else None
    prefix = f'$(find-pkg-share {package})/'
    for key in ('default_nav_to_pose_bt_xml', 'default_nav_through_poses_bt_xml'):
        value = params.get(key) if isinstance(params, dict) else None
        if not isinstance(value, str) or not value.startswith(prefix):
            raise ValueError(f'{path}: bt_navigator.{key} expected {prefix}...')
        relative = value[len(prefix):]
        if not re.fullmatch(r'(?:[a-zA-Z0-9_-]+/)*[a-zA-Z0-9_.-]+\.xml', relative):
            raise ValueError(f'{path}: invalid bt_navigator.{key}')
        yield relative


def vision_features(capabilities):
    data = mapping(capabilities)
    vision = data.get('vision')
    if set(data) != {'vision'} or not isinstance(vision, dict) or set(vision) != {'allowed_features'}:
        raise ValueError(f'{capabilities}: expected only vision.allowed_features')
    ids = vision.get('allowed_features') if isinstance(vision, dict) else None
    if not isinstance(ids, list) or any(type(x) is not int or not 1 <= x <= 2147483647 for x in ids):
        raise ValueError(f'{capabilities}: vision.allowed_features requires a list of positive int32 IDs')
    return ids


def validate(services, installed=False):
    root = workspace(services['robot_core'])
    if root != workspace(services['vision']):
        raise ValueError('Both roles must use the same ZKXS_WORKTREE')
    if services['robot_core']['environment']['ZKXS_VEHICLE_ID'] != services['vision']['environment']['ZKXS_VEHICLE_ID']:
        raise ValueError('ZKXS_VEHICLE_ID mismatch')
    selected = role_package(services['robot_core'])
    if selected != role_package(services['vision']):
        raise ValueError('ZKXS_VEHICLE_TYPE mismatch between roles')
    package = root / 'model/launch' / selected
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
    ids = vision_features(capabilities)
    airy_address(services['robot_core'])
    for name, node, keys in (
            ('orbbec', '/camera/camera', ('enable_color', 'enable_depth', 'depth_registration')),
            ('track_sdk', 'track_sdk', ('serial_device', 'baud_rate', 'model_code', 'wheel_radius_m',
                                        'wheel_track_m', 'standstill_wheel_rad_s'))):
        path = config / 'devices' / (name + '.yaml')
        section = mapping(path).get(node)
        params = section.get('ros__parameters') if isinstance(section, dict) else None
        for key in keys:
            if not isinstance(params, dict) or key not in params:
                raise ValueError(f'{path}: missing {node}.ros__parameters.{key}')
        if name == 'track_sdk' and params['model_code'] == 0x5A4B00D6:
            modes = params.get('control_modes')
            if (params.get('chassis_type') != 'tracked' or not isinstance(modes, list) or not modes
                    or any(mode not in ('steering', 'pivot') for mode in modes)
                    or len(set(modes)) != len(modes)):
                raise ValueError(f'{path}: D6 requires chassis_type tracked and a nonempty unique '
                                 'control_modes subset of steering, pivot')
    functions = ('date_adapter', 'mola', 'mola_grid', 'mola-navigation-deskew', 'nav2')
    for name in functions:
        mapping(config / 'function' / (name + '.yaml'))
    nav2 = config / 'function/nav2.yaml'
    trees = list(behavior_trees(nav2, selected))
    source_business = business_parameters(config / 'function/business.yaml')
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
        if 'zkxs_vehicle_selection' not in mapping(defaults)['build']['packages-up-to']:
            raise ValueError(f'{defaults}: expected zkxs_vehicle_selection in packages-up-to')
        share = root / 'install' / role / selected / 'share' / selected
        for retired in ('track.launch.py', 'vision/launch/function/inference.launch.py',
                        'robot_core/launch/function/lidar_pipeline.launch.py'):
            old = share / retired
            if old.exists() or old.is_symlink():
                if installed:
                    raise ValueError(f'Rebuild before starting: obsolete {old}')
                print(f'[WARN] Obsolete {old} will be removed at build')
        if installed:
            assets = [role + '/' + role + '.launch.py']
            if role == 'robot_core':
                assets += ['vehicle_config.py', 'robot_core/config/startup.yaml', 'robot_core/config/function/nav2.yaml',
                           'robot_core/config/function/business.yaml',
                           'robot_core/config/devices/track_sdk.yaml',
                           'robot_core/config/devices/orbbec.yaml', 'robot_core/config/devices/airy.yaml']
                assets += [f'robot_core/config/function/{name}.yaml' for name in functions]
                assets += [f'robot_core/launch/devices/{name}.launch.py' for name in devices]
                assets += [f'robot_core/launch/function/{name}.launch.py'
                           for name in ('date_adapter', 'navigation', 'mola', 'mola_grid')]
                assets += trees
            else:
                assets.append('vision/config/capabilities.yaml')
            for asset in assets:
                path = share / asset
                if path.is_symlink() and path.readlink().is_relative_to('/workspace/zkxs'):
                    path = root / path.readlink().relative_to('/workspace/zkxs')
                if not path.is_file():
                    raise ValueError(f'Missing installed {path}')
                if asset.endswith('/nav2.yaml') and path.read_bytes() != nav2.read_bytes():
                    raise ValueError(f'{path}: installed Nav2 configuration differs from source')
                if asset == 'vision/config/capabilities.yaml' and vision_features(path) != ids:
                    raise ValueError(f'{path}: installed vision configuration differs from source')
                if asset.endswith('/business.yaml'):
                    if business_parameters(path) != source_business:
                        raise ValueError(f'{path}: installed business parameters differ from source')
    paths = [core / 'robot_core.launch.py', package / 'vision/vision.launch.py',
             root / 'docker/vehicle-package.sh', root / 'docker/run-launch.sh']
    for driver, entry in (('track_sdk', 'track_sdk.launch.py'), ('rslidar_sdk', 'start.py'),
                          ('rslidar_sdk', 'lidar_drive.launch.py'), ('orbbec_drive', 'orbbec_drive.launch.py')):
        paths.append(root / 'model/drivers' / driver / 'launch' / entry)
    paths.append(root / 'model/drivers/zkxs_device_launch/zkxs_device_launch/__init__.py')
    paths.extend(core / 'launch/devices' / (name + '.launch.py') for name in devices)
    paths.extend(core / 'launch/function' / (name + '.launch.py')
                 for name in ('date_adapter', 'navigation', 'mola', 'mola_grid'))
    paths.extend(package / relative for relative in trees)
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
        'ZKXS_GATEWAY_CONFIG': 'function/business.yaml vehicle_gateway',
        'ZKXS_TASK_EXECUTOR_CONFIG': 'function/business.yaml task_executor',
    }
    for key, target in targets.items():
        if environment.get(key):
            print(f'[WARN] Ignoring retired {key}. Use {target}.', file=sys.stderr)


if __name__ == '__main__':
    if sys.argv[1:2] == ['--package']:
        try:
            print(vehicle_package(Path(sys.argv[2]), sys.argv[3] if len(sys.argv) > 3
                                  else os.environ.get('ZKXS_VEHICLE_TYPE')))
        except (OSError, ValueError) as error:
            sys.exit(str(error))
    else:
        retired(json.load(sys.stdin)['services']['retired']['environment'])
