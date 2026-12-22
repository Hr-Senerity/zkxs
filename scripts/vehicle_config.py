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


def registered_vehicle(registry, kind):
    table = {}
    default = None
    try:
        for dep in ET.parse(registry).findall('exec_depend'):
            # A vehicle key may start with digits (e.g. 4wd). ROS packages still start with a letter.
            match = re.fullmatch(
                r"\$ZKXS_VEHICLE_TYPE == '([0-9]*[a-z][a-z0-9_]*)'( or \$ZKXS_VEHICLE_TYPE == '')?",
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
        return default if kind is None else kind, selected
    except ET.ParseError as exc:
        raise ValueError(f'Invalid vehicle manifest: {exc}') from exc


def vehicle_package(root, kind):
    launch = root / 'model/launch'
    _, selected = registered_vehicle(launch / 'zkxs_vehicle_selection/package.xml', kind)
    manifest = launch / selected / 'package.xml'
    try:
        name = ET.parse(manifest).findtext('name')
    except ET.ParseError as exc:
        raise ValueError(f'{manifest}: invalid vehicle manifest') from exc
    if name != selected:
        raise ValueError(f'{manifest}: expected package {selected}')
    return selected


def model_ids(table, profile, env):
    ids = {}
    for role in ('lidar', 'imu', 'camera', 'compute'):
        key = 'ZKXS_' + role.upper() + '_MODEL'
        value = env.get(key, profile['defaults'][role])
        if not isinstance(value, str) or not re.fullmatch('[a-z][a-z0-9_]*', value) or value not in table[role]:
            raise ValueError(f'Unsupported {key}={value!r}')
        ids[role + '_model'] = value
    if table['imu'][ids['imu_model']]['integrated_in'] != ids['lidar_model']:
        raise ValueError('ZKXS_IMU_MODEL is incompatible with ZKXS_LIDAR_MODEL')
    for role in ('lidar', 'imu', 'camera', 'compute'):
        choices = profile['compatible'][role]
        if not isinstance(choices, list) or ids[role + '_model'] not in choices:
            raise ValueError(f'Incompatible {role} for selected chassis and sensor mounts')
    return ids


def check_mounts(urdf, frames):
    try:
        model = ET.parse(urdf)
    except ET.ParseError as exc:
        raise ValueError(f'{urdf}: invalid sensor mounts') from exc
    for frame in frames:
        joints = [joint for joint in model.findall('joint') if joint.find('child') is not None
                  and joint.find('child').get('link') == frame]
        if len(joints) != 1 or joints[0].get('type') != 'fixed' or joints[0].find('parent') is None or (
                joints[0].find('parent').get('link') != 'base_link' or joints[0].find('origin') is None):
            raise ValueError(f'{urdf}: missing unique fixed base_link mount for {frame}')
        for key in ('xyz', 'rpy'):
            numbers = joints[0].find('origin').get(key, '').split()
            if len(numbers) != 3 or not all(math.isfinite(float(x)) for x in numbers):
                raise ValueError(f'{urdf}: invalid {frame} {key}')


def check_sources(config, lidar, imu, adapter_path=None):
    path = config / 'devices' / lidar['config']
    data = mapping(path)
    head, = data['lidar']
    driver, ros = head['driver'], head['ros']
    if (lidar['network'] != 'airy_ipv4' or driver['lidar_type'] != 'RSAIRY'
            or driver['ts_first_point'] is not True or type(driver['use_lidar_clock']) is not bool
            or type(data['common']['msg_source']) is not int or data['common']['msg_source'] != 1
            or data['common']['send_point_cloud_ros'] is not True):
        raise ValueError(f'{path}: incompatible Airy source or point timestamps')
    ports = [driver[k] for k in ('msop_port', 'difop_port', 'imu_port')]
    if any(type(x) is not int or not 1 <= x <= 65535 for x in ports) or len(set(ports)) != 3:
        raise ValueError(f'{path}: invalid Airy MSOP/DIFOP/IMU ports')
    pipeline = mapping(adapter_path or config / 'function/date_adapter.yaml')
    corrected = pipeline['airy_imu_adapter']['ros__parameters']
    points = pipeline['pointcloud_filter']['ros__parameters']
    mola = mapping(config / 'function/mola.yaml')['launch_arguments']
    rotation = corrected['calibration']['rotation_xyzw']
    if (not isinstance(rotation, list) or len(rotation) != 4
            or any(type(x) not in (int, float) or not math.isfinite(x) for x in rotation)
            or not math.isclose(sum(x*x for x in rotation), 1, abs_tol=1e-3)):
        raise ValueError(f'{config}: invalid IMU calibration quaternion')
    if (ros['ros_frame_id'] != lidar['frame'] or corrected['frames']['output_imu'] != lidar['frame']
            or corrected['calibration']['enabled'] is not True or points['deskew']['enabled'] is not False
            or points['deskew']['frames']['lidar'] != lidar['frame']
            or ros['ros_send_point_cloud_topic'] != lidar['raw'] or points['topics']['input_cloud'] != lidar['raw']
            or ros['ros_send_imu_data_topic'] != imu['raw'] or corrected['topics']['input_imu'] != imu['raw']
            or corrected['topics']['output_imu'] != imu['corrected'] or mola['imu_topic_name'] != imu['corrected']
            or points['topics']['output_cloud'] != lidar['filtered'] or mola['lidar_topic_name'] != lidar['filtered']):
        raise ValueError(f'{config}: LiDAR, IMU, date_adapter and MOLA source/frame mismatch')


def camera_profile(config, camera, compute, enabled):
    path = config / 'devices' / camera['config']
    opts = mapping(path)[camera['node']]['ros__parameters']
    for key in ('enable_color', 'enable_depth', 'depth_registration', 'enable_frame_sync', 'enable_nv12_pool'):
        if type(opts.get(key, False)) is not bool:
            raise ValueError(f'{path}: expected boolean {key}')
    socket = opts.get('nv12_socket', '/run/zkxs-camera/nv12.sock')
    if not isinstance(socket, str) or not socket.startswith('/') or len(socket.encode()) >= 108:
        raise ValueError(f'{path}: invalid nv12_socket')
    pool = opts.get('enable_nv12_pool', False)
    fmt = opts['color_format']
    for supported in (camera['inputs'], compute['inputs']):
        if not isinstance(supported, list) or any(item not in ('raw', 'mjpg', 'nv12') for item in supported):
            raise ValueError(f'{path}: invalid camera/compute inputs')
    inputs = set(camera['inputs']).intersection(compute['inputs'])
    if not pool:
        inputs.discard('nv12')
    if fmt not in camera['formats'] or 'raw' not in inputs or (pool and (
            fmt != 'YUYV' or 'nv12' not in inputs or not compute['hevc'] or
            (opts['color_width'], opts['color_height'], opts['color_fps']) != (1280, 720, 30))):
        raise ValueError(f'{path}: incompatible camera/compute inputs or NV12 profile')
    color = enabled and opts['enable_color']
    depth = enabled and opts['enable_depth']
    aligned = color and depth and opts['depth_registration']
    if aligned and (opts['depth_format'] != 'Y16' or not opts['enable_frame_sync']
                    or opts['depth_fps'] != opts['color_fps'] or opts.get('enable_depth_scale') is not True
                    or opts['align_target_stream'] != 'COLOR' or opts['frame_aggregate_mode'] != 'full_frame'
                    or opts['align_mode'] not in (('SW',) if fmt == 'MJPG' else ('HW', 'SW'))):
        raise ValueError(f'{path}: require synchronized COLOR-aligned Y16; MJPG requires SW alignment')
    camera_tf = opts.get('publish_tf', True)
    if type(camera_tf) is not bool or opts.get('camera_name', 'camera') + '_link' != camera['frame']:
        raise ValueError(f'{path}: invalid camera transform or camera mount')
    return dict(camera_tf=camera_tf, socket=socket, inputs=sorted(inputs), default='nv12' if pool else 'raw',
                color=color, depth=depth, aligned=aligned, hevc=color and pool and compute['hevc'])


def resolve_hardware(package, env, table_path, registry):
    kind, expected = registered_vehicle(registry, env.get('ZKXS_VEHICLE_TYPE'))
    if package.name != expected:
        raise ValueError(f'ZKXS_VEHICLE_TYPE={kind} requires {expected}, got {package.name}')
    config = package / 'robot_core/config'
    try:
        table = mapping(table_path)
        entry = ET.parse(package / 'package.xml').find('export/zkxs_hardware')
        if entry is None:
            raise ValueError(f'{package}: missing zkxs_hardware profile')
        profile = table['profiles'][entry.attrib['profile']]
        ids = model_ids(table, profile, env)
        hw = {role: table[role][ids[role + '_model']] for role in ('lidar', 'imu', 'camera', 'compute')}
        hw.update(identity=dict(vehicle_type=kind, **ids), drive=profile['drive'], mounts=profile['mounts'])
        if hw['compute']['backend'] != 'jetson_r36' or type(hw['compute']['hevc']) is not bool:
            raise ValueError(f'{table_path}: unsupported compute backend')
        features = hw['compute']['allowed_features']
        if not isinstance(features, list) or any(type(i) is not int or not 1 <= i <= 2147483647 for i in features):
            raise ValueError(f'{table_path}: invalid compute.allowed_features')
        for role in ('lidar', 'drive', 'camera'):
            if not re.fullmatch(r'[a-zA-Z0-9_-]+\.yaml', hw[role]['config']):
                raise ValueError(f'{table_path}: invalid {role} configuration file')
        for role in ('camera', 'drive', 'mounts', 'lidar'):
            if not re.fullmatch(r'[a-z][a-z0-9_]*', hw[role]['package']):
                raise ValueError(f'{table_path}: invalid {role} package')
            if role != 'lidar' and not re.fullmatch(r'[a-zA-Z0-9_-]+\.launch\.py', hw[role]['launch']):
                raise ValueError(f'{table_path}: invalid {role} launch')
        if not re.fullmatch(r'[a-zA-Z0-9_-]+\.urdf', hw['mounts']['urdf']):
            raise ValueError(f'{table_path}: invalid sensor URDF')
        devices = mapping(config / 'startup.yaml')['devices']
        if any(devices[name]['startup'] not in ('manual', 'auto', 'disabled')
               for name in ('lidar', 'orbbec', 'sensor_kit', 'track_drive')):
            raise ValueError(f'{config}: invalid startup policy')
        hw['cloud'] = devices['lidar']['startup'] != 'disabled'
        hw['media'] = camera_profile(config, hw['camera'], hw['compute'], devices['orbbec']['startup'] != 'disabled')
        hw['vision_mount'] = devices['sensor_kit']['startup'] != 'disabled' and hw['media']['camera_tf']
        check_sources(config, hw['lidar'], hw['imu'])
        return hw
    except (KeyError, TypeError, ET.ParseError) as exc:
        raise ValueError(f'{package}: incomplete hardware configuration: {exc}') from exc


def source_hardware(root, package, env):
    return resolve_hardware(package, env, root / 'model/common/zkxs_device_launch/config/hardware.yaml',
                            root / 'model/launch/zkxs_vehicle_selection/package.xml')


def business_parameters(path, hardware=None):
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
        if hardware is None:
            package = path.parents[3]
            root = package.parents[2]
            hardware = source_hardware(root, package, os.environ)
        media = hardware['media']
        data['vehicle_gateway'].update(nv12_socket=media['socket'], enable_nv12_preview=media['hevc'],
                                       enable_depth_preview=media['depth'], enable_cloud_preview=hardware['cloud'])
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


def lidar_file(core):
    root = workspace(core)
    package = root / 'model/launch' / role_package(core)
    hw = source_hardware(root, package, core['environment'])
    if hw['lidar']['network'] != 'airy_ipv4':
        raise ValueError('ZKXS_AIRY_HOST_INTERFACE requires Airy networking')
    return package / 'robot_core/config/devices' / hw['lidar']['config']


def airy_address(core):
    path = lidar_file(core)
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
    hw = source_hardware(root, package, services['robot_core']['environment'])
    other = source_hardware(root, package, services['vision']['environment'])
    for key, value in hw['identity'].items():
        if other['identity'][key] != value:
            raise ValueError(f'ZKXS_{key.upper()} mismatch between roles')
    kit = hw['mounts']
    check_mounts(root / 'model/vehicle' / kit['package'] / 'urdf' / kit['urdf'],
                 (hw['lidar']['frame'], hw['camera']['frame']))
    airy_address(services['robot_core'])
    for name, node, keys in (
            ('camera', hw['camera']['node'], ('enable_color', 'enable_depth', 'depth_registration')),
            ('drive', hw['drive']['package'], ('serial_device', 'baud_rate', 'model_code', 'wheel_radius_m',
                                        'wheel_track_m', 'standstill_wheel_rad_s'))):
        path = config / 'devices' / hw[name]['config']
        section = mapping(path).get(node)
        params = section.get('ros__parameters') if isinstance(section, dict) else None
        for key in keys:
            if not isinstance(params, dict) or key not in params:
                raise ValueError(f'{path}: missing {node}.ros__parameters.{key}')
        if name == 'drive' and params['model_code'] != hw['drive']['model_code']:
            raise ValueError(f'{path}: incompatible model_code for selected chassis')
        if name == 'drive' and params['model_code'] == 0x5A4B00D6:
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
    source_business = business_parameters(config / 'function/business.yaml', hw)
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
            prefix = root / 'install' / role
            def installed_path(path):
                if path.is_symlink() and path.readlink().is_relative_to('/workspace/zkxs'):
                    path = root / path.readlink().relative_to('/workspace/zkxs')
                if not path.is_file():
                    raise ValueError(f'Missing installed {path}')
                return path

            for pkg, asset, source in (
                    ('zkxs_device_launch', 'config/hardware.yaml', 'common'),
                    ('zkxs_vehicle_selection', 'package.xml', 'launch')):
                installed_file = installed_path(prefix / pkg / 'share' / pkg / asset)
                if installed_file.read_bytes() != (root / 'model' / source / pkg / asset).read_bytes():
                    raise ValueError(f'{installed_file}: installed hardware selection differs from source')
            if role == 'robot_core':
                mount = Path('urdf') / kit['urdf']
                path = installed_path(prefix / kit['package'] / 'share' / kit['package'] / mount)
                if path.read_bytes() != (root / 'model/vehicle' / kit['package'] / mount).read_bytes():
                    raise ValueError(f'{path}: installed sensor mounts differ from source')
            assets = [role + '/' + role + '.launch.py', 'vehicle_config.py', 'package.xml',
                      'robot_core/config/startup.yaml', 'robot_core/config/function/date_adapter.yaml',
                      'robot_core/config/function/mola.yaml']
            assets += ['robot_core/config/devices/' + hw[key]['config'] for key in ('drive', 'lidar', 'camera')]
            if role == 'robot_core':
                assets += ['robot_core/config/function/business.yaml']
                assets += [f'robot_core/config/function/{name}.yaml' for name in functions]
                assets += [f'robot_core/launch/devices/{name}.launch.py' for name in devices]
                assets += [f'robot_core/launch/function/{name}.launch.py'
                           for name in ('date_adapter', 'navigation', 'mola', 'mola_grid')]
                assets += trees
            else:
                assets.append('vision/config/capabilities.yaml')
            for asset in assets:
                path = installed_path(share / asset)
                source = root / 'scripts/vehicle_config.py' if asset == 'vehicle_config.py' else package / asset
                if asset != 'vision/config/capabilities.yaml' and not asset.endswith('/nav2.yaml') and (
                        path.read_bytes() != source.read_bytes()):
                    raise ValueError(f'{path}: installed {asset} differs from source')
                if asset.endswith('/nav2.yaml') and path.read_bytes() != nav2.read_bytes():
                    raise ValueError(f'{path}: installed Nav2 configuration differs from source')
                if asset == 'vision/config/capabilities.yaml' and vision_features(path) != ids:
                    raise ValueError(f'{path}: installed vision configuration differs from source')
                if asset.endswith('/business.yaml'):
                    if business_parameters(path, hw) != source_business:
                        raise ValueError(f'{path}: installed business parameters differ from source')
    paths = [core / 'robot_core.launch.py', package / 'vision/vision.launch.py',
             root / 'docker/vehicle-package.sh', root / 'docker/run-launch.sh']
    for role in ('drive', 'camera'):
        paths.append(root / 'model/drivers' / hw[role]['package'] / 'launch' / hw[role]['launch'])
    paths.append(root / 'model/vehicle' / kit['package'] / 'launch' / kit['launch'])
    paths.append(root / 'model/drivers' / hw['lidar']['package'] / 'package.xml')
    paths.append(root / 'model/common/zkxs_device_launch/zkxs_device_launch/__init__.py')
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
    if sys.argv[1:] == ['--lidar-file']:
        print(lidar_file(json.load(sys.stdin)['services']['robot_core']))
    elif sys.argv[1:2] == ['--package']:
        try:
            root = Path(sys.argv[2])
            package = vehicle_package(root, sys.argv[3] if len(sys.argv) > 3 else os.environ.get('ZKXS_VEHICLE_TYPE'))
            if len(sys.argv) == 3:
                source_hardware(root, root / 'model/launch' / package, os.environ)
            print(package)
        except (OSError, ValueError) as error:
            sys.exit(str(error))
    else:
        retired(json.load(sys.stdin)['services']['retired']['environment'])
