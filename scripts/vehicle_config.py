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


RETIRED_ASSETS = (
    'track.launch.py', 'vision/launch/function/inference.launch.py',
    'robot_core/launch/function/lidar_pipeline.launch.py',
    'robot_core/launch/rm3_paired_readonly.launch.py',
    'robot_core/config/devices/rm3_arbiter.yaml',
)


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
            # Vehicle IDs (e.g. s4wd) name ROS packages. 4WD is a chassis class.
            match = re.fullmatch(
                r"\$AETHER_VEHICLE_TYPE == '([a-z][a-z0-9_]*)'( or \$AETHER_VEHICLE_TYPE == '')?",
                dep.get('condition', ''))
            package = dep.text or ''
            if not match or not re.fullmatch('[a-z][a-z0-9_]*', package):
                raise ValueError(f'{registry}: invalid vehicle dependency {package}')
            key, fallback = match.groups()
            if key in table or package in table.values() or (fallback and default):
                raise ValueError(f'{registry}: duplicate vehicle entry {key}')
            if package != key + '_launch':
                raise ValueError(f'{registry}: {key} requires {key}_launch')
            table[key] = package
            if fallback:
                default = key
        if not default:
            raise ValueError(f'{registry}: missing default vehicle')
        selected = table.get(default if kind is None else kind)
        if not selected:
            raise ValueError(f'{registry}: unsupported AETHER_VEHICLE_TYPE={kind!r}')
        return default if kind is None else kind, selected
    except ET.ParseError as exc:
        raise ValueError(f'Invalid vehicle manifest: {exc}') from exc


def vehicle_package(root, kind):
    launch = root / 'model/launch'
    _, selected = registered_vehicle(launch / 'aether_vehicle_selection/package.xml', kind)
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
        key = 'AETHER_' + role.upper() + '_MODEL'
        value = env.get(key, profile['defaults'][role])
        if not isinstance(value, str) or not re.fullmatch('[a-z][a-z0-9_]*', value) or value not in table[role]:
            raise ValueError(f'Unsupported {key}={value!r}')
        ids[role + '_model'] = value
    if table['imu'][ids['imu_model']]['integrated_in'] != ids['lidar_model']:
        raise ValueError('AETHER_IMU_MODEL is incompatible with AETHER_LIDAR_MODEL')
    for role in ('lidar', 'imu', 'camera', 'compute'):
        choices = profile['compatible'][role]
        if not isinstance(choices, list) or ids[role + '_model'] not in choices:
            raise ValueError(f'Incompatible {role} for selected chassis and sensor mounts')
    return ids


# Installed launches also use this file without access to host deployment helpers.
# Only ABIs implemented by the drivers and container images may be selected.
# One supported ABI tuple (platform, Core runtime, Vision runtime, conversion, encoder).
# It validates the declaration; defaults and dispatch always come from the table.
BACKEND_ABI = {'jetson_r36': ('linux/arm64', 'runc', 'nvidia', 'vic', 'nvenc')}


def compute_profile(table, model):
    """Resolve a board without accepting executable paths or driver switches from YAML."""
    board = table['compute'][model]
    if not isinstance(board, dict) or set(board) != {'backend', 'inputs', 'allowed_features'}:
        raise ValueError(f'{model}: expected compute backend, inputs and allowed_features')
    key = board['backend']
    if not isinstance(key, str) or key not in BACKEND_ABI:
        raise ValueError(f'{model}: unsupported compute backend {key!r}')
    spec = table['backends'][key]
    if (not isinstance(spec, dict) or set(spec) != {'platform', 'runtimes', 'conversion', 'encoder'}
            or not isinstance(spec['runtimes'], dict) or set(spec['runtimes']) != {'robot_core', 'vision'}
            or (spec['platform'], spec['runtimes']['robot_core'], spec['runtimes']['vision'],
                spec['conversion'], spec['encoder']) != BACKEND_ABI[key]):
        raise ValueError(f'{model}: invalid {key} backend contract')
    inputs = board['inputs']
    if (not isinstance(inputs, list) or not inputs
            or any(i not in ('raw', 'mjpg', 'nv12') for i in inputs) or len(set(inputs)) != len(inputs)):
        raise ValueError(f'{model}: invalid compute.inputs')
    features = board['allowed_features']
    if (not isinstance(features, list) or any(type(i) is not int or not 1 <= i <= 2147483647 for i in features)
            or len(set(features)) != len(features)):
        raise ValueError(f'{model}: invalid compute.allowed_features')
    return dict(board, hevc=spec['encoder'] == 'nvenc'), spec


def check_mounts(urdf, hw):
    """Check the selected literal origins without running Xacro on the deployment host."""
    xacro = '{http://www.ros.org/wiki/xacro}'
    try:
        model = ET.parse(urdf)
    except ET.ParseError as exc:
        raise ValueError(f'{urdf}: invalid sensor mounts') from exc
    elements = list(model.getroot())
    frames = {role: hw[role]['frame'] for role in ('lidar', 'camera')}
    if hw['mounts'].get('camera_mount') is False:
        del frames['camera']
    if hw['mounts']['package'] == 'track_sensor_kit':
        frames['board_imu'] = 'imu_link'
    for role, frame in frames.items():
        joints = [joint for joint in model.findall('joint') if joint.find('child') is not None
                  and joint.find('child').get('link') == frame]
        if len(joints) != 1 or joints[0].get('type') != 'fixed' or joints[0].find('parent') is None or (
                joints[0].find('parent').get('link') != 'base_link'):
            raise ValueError(f'{urdf}: missing unique fixed base_link mount for {frame}')
        source = joints[0]
        calls = source.findall(xacro + 'call')
        if role != 'board_imu' and urdf.suffix == '.xacro':
            name = role + '_' + hw['identity'][role + '_model']
            macros = [m for m in model.findall(xacro + 'macro') if m.get('name') == name]
            if (len(macros) != 1 or len(calls) != 1 or source.findall('origin')
                    or calls[0].get('macro') != f'{role}_$(arg {role}_model)'):
                raise ValueError(f'{urdf}: expected one mount for {name} on {frame}')
            if elements.index(macros[0]) > elements.index(source):
                raise ValueError(f'{urdf}: define {name} before its joint')
            source = macros[0]
            # A camera sharing an existing mounting plate can alias one literal origin.
            if role == 'camera' and len(source) == 1 and source[0].tag.startswith(xacro + 'camera_'):
                target = source[0].tag.removeprefix(xacro)
                matches = [m for m in model.findall(xacro + 'macro') if m.get('name') == target]
                if (len(matches) != 1 or source[0].attrib or len(source[0]) or len(matches[0]) != 1
                        or elements.index(matches[0]) >= elements.index(source)):
                    raise ValueError(f'{urdf}: invalid shared camera mount {target}')
                source = matches[0]
        elif calls:
            raise ValueError(f'{urdf}: unexpected Xacro call for {frame}')
        origins = source.findall('origin')
        if len(origins) != 1:
            raise ValueError(f'{urdf}: expected one origin for {frame}')
        for key in ('xyz', 'rpy'):
            numbers = origins[0].get(key, '').split()
            if len(numbers) != 3 or not all(math.isfinite(float(x)) for x in numbers):
                raise ValueError(f'{urdf}: invalid {frame} {key}')


def selected_box(points, model):
    """Resolve startup overrides in the raw cloud frame. Never fall back to another mount."""
    box = points.get('box_filter')
    if (not isinstance(box, dict) or set(box) != {'enabled', 'mode', 'models'}
            or type(box['enabled']) is not bool or box['mode'] not in ('exclude_inside', 'keep_inside')
            or not isinstance(box['models'], dict) or model not in box['models']):
        raise ValueError(f'Missing or invalid box_filter.models for {model}')
    keys = [f'{edge}_{axis}_m' for axis in 'xyz' for edge in ('min', 'max')]
    for name, limits in box['models'].items():
        if (not isinstance(name, str) or not re.fullmatch('[a-z][a-z0-9_]*', name)
                or not isinstance(limits, dict) or set(limits) != set(keys)
                or any(type(x) not in (int, float) or not -sys.float_info.max <= x <= sys.float_info.max
                       for x in limits.values())
                or any(limits[f'min_{a}_m'] > limits[f'max_{a}_m'] for a in 'xyz')):
            raise ValueError(f'Invalid box_filter.models bounds for {name}')
    return {f'box_filter.{key}': float(box['models'][model][key]) for key in keys}


def check_sources(config, lidar, imu, model, adapter_path=None):
    path = config / 'devices' / lidar['config']
    data = mapping(path)
    if (lidar['frame'] != 'lidar_link' or lidar['node'] != lidar['package']
            or imu['adapter'] != 'airy_imu_adapter_buffered'):
        raise ValueError(f'{path}: unsupported sensor frame or node')
    if lidar['network'] == 'livox_ipv4':
        settings = data['livox']
        ports = ('discovery_port', 'control_port', 'state_port', 'point_port', 'imu_port', 'log_port')
        if (lidar['package'] != 'livox_sdk' or lidar['plugin'] != 'livox::Mid360sComponent'
                or imu['integrated_in'] != 'livox_mid360s' or lidar['diagnostic_id'] != 'livox_mid360s'
                or data['host_network']['ipv4_cidr'] != '192.168.1.50/24'
                or settings['host_ip'] != '192.168.1.50'
                or not isinstance(settings['sn'], str) or not re.fullmatch(r'[!-~]{0,15}', settings['sn'])
                or set(settings) != {'host_ip', 'sn', 'frame_id', *ports}
                or any(type(settings[k]) is not int or settings[k] != p
                       for k, p in zip(ports, (56000, 56101, 56201, 56301, 56401, 56501)))
                or imu['rotation_xyzw'] != [0., 0., 0., 1.]
                or any(type(value) is not float for value in imu['rotation_xyzw'])):
            raise ValueError(f'{path}: incompatible MID-360S device, network or calibration')
        ros = {'ros_frame_id': settings['frame_id'], 'ros_send_point_cloud_topic': lidar['raw'],
               'ros_send_imu_data_topic': imu['raw']}
    else:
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
        if (lidar['package'] != 'rslidar_sdk' or imu['integrated_in'] != 'rs_airy'
                or lidar['plugin'] != 'robosense::lidar::RslidarSdkComponent'
                or lidar['diagnostic_id'] != 'airy_lidar' or ros.get('imu_acceleration_si') is not True
                or ros.get('imu_kalman_enabled', False) is not False):
            raise ValueError(f'{path}: expected RSAIRY native axes and SI output')
    pipeline = mapping(adapter_path or config / 'function/date_adapter.yaml')
    corrected = pipeline['airy_imu_adapter']['ros__parameters']
    points = pipeline['pointcloud_filter']['ros__parameters']
    settings = mapping(config / 'function/mola.yaml')
    if settings['environment'].get('MOLA_TF_FOOTPRINT_LINK') != '':
        raise ValueError(f'{config}: disable optional MOLA footprint TF with an empty frame')
    mola = settings['launch_arguments']
    rotation = corrected['calibration']['rotation_xyzw']
    if (not isinstance(rotation, list) or len(rotation) != 4
            or any(type(x) not in (int, float) or not math.isfinite(x) for x in rotation)
            or not math.isclose(sum(x*x for x in rotation), 1, abs_tol=1e-3)):
        raise ValueError(f'{config}: invalid IMU calibration quaternion')
    if ((lidar['raw'], lidar['filtered'], imu['raw'], imu['corrected']) !=
            ('/lidar/points_raw', '/lidar/points_filtered', '/lidar/imu_raw', '/lidar/imu')
            or type(corrected['calibration']['linear_acceleration_scale']) is not float
            or corrected['calibration']['linear_acceleration_scale'] != 1.0
            or ros['ros_frame_id'] != lidar['frame'] or corrected['frames']['output_imu'] != lidar['frame']
            or corrected['calibration']['enabled'] is not True or points['deskew']['enabled'] is not False
            or points['deskew']['frames']['lidar'] != lidar['frame']
            or ros['ros_send_point_cloud_topic'] != lidar['raw'] or points['topics']['input_cloud'] != lidar['raw']
            or ros['ros_send_imu_data_topic'] != imu['raw'] or corrected['topics']['input_imu'] != imu['raw']
            or corrected['topics']['output_imu'] != imu['corrected'] or mola['imu_topic_name'] != imu['corrected']
            or points['topics']['output_cloud'] != lidar['filtered'] or mola['lidar_topic_name'] != lidar['filtered']):
        raise ValueError(f'{config}: LiDAR, IMU, date_adapter and MOLA source/frame mismatch')
    return selected_box(points, model)


def camera_parameters(path, camera, model, *, require_models=True):
    """Resolve a single camera parameter set for preflight and both launch paths."""
    pid = camera.get('expected_device_pid')
    if type(pid) is not int or not 0 < pid <= 0xffff:
        raise ValueError(f'{model}: invalid expected_device_pid')
    data = mapping(path)
    node = camera['node']
    params = data[node]['ros__parameters']
    if not isinstance(params, dict) or {'expected_device_pid', 'camera_models', 'camera_link_frame_id'}.intersection(params):
        raise ValueError(f'{path}: invalid common camera parameters or hardware PID/mount override')
    mount = camera.get('frame')
    if not isinstance(mount, str) or not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*', mount):
        raise ValueError(f'{model}: invalid camera mount')
    keys = ('depth_width', 'depth_height')
    if require_models or 'camera_models' in data:
        models = data.get('camera_models')
        if (set(data) != {node, 'camera_models'} or not isinstance(models, dict)
                or model not in models or set(keys).intersection(params)):
            raise ValueError(f'{path}: expected camera_models.{model} with no common depth dimensions')
        dimensions = models[model]
        if (not isinstance(dimensions, dict) or set(dimensions) != set(keys)
                or any(type(n) is not int or not 0 < n <= 65535 for n in dimensions.values())):
            raise ValueError(f'{path}: invalid depth dimensions for camera_models.{model}')
        params.update(dimensions)
    # Also check a standalone, single-model parameter file before opening USB.
    if params.get('depth_registration') and (params.get('align_mode') == 'HW' or params.get('enable_nv12_pool')):
        needs_pool = camera.get('hw_d2c_requires_nv12', False)
        if type(needs_pool) is not bool:
            raise ValueError(f'{model}: expected boolean hw_d2c_requires_nv12')
        if needs_pool and params.get('enable_nv12_pool') is not True:
            raise ValueError(f'{path}: {model} HW D2C requires NV12 grid validation; use SW alignment without the pool')
        expected = camera.get('hw_d2c_depth')
        size = [params.get(k) for k in keys]
        if (not isinstance(expected, list) or size != expected
                or any(type(n) is not int or not 0 < n <= 65535 for n in size + expected)):
            raise ValueError(f'{path}: {model} HW D2C requires depth dimensions {expected}, got {size}')
    return dict(params, expected_device_pid=pid, camera_link_frame_id=mount)


def camera_profile(config, camera, compute, enabled, model, require_models):
    path = config / 'devices' / camera['config']
    opts = camera_parameters(path, camera, model, require_models=require_models)
    for key in ('enable_color', 'enable_depth', 'depth_registration', 'enable_frame_sync', 'enable_nv12_pool'):
        if type(opts.get(key, False)) is not bool:
            raise ValueError(f'{path}: expected boolean {key}')
    socket = opts.get('nv12_socket', '/run/aether-camera/nv12.sock')
    if not isinstance(socket, str) or not socket.startswith('/') or len(socket.encode()) >= 108:
        raise ValueError(f'{path}: invalid nv12_socket')
    pool = opts.get('enable_nv12_pool', False)
    if enabled and pool:
        slots = opts.get('nv12_pool_slots', 6)
        if type(slots) is not int or slots not in (6, 8):
            raise ValueError(f'{path}: nv12_pool_slots must be 6 or 8')
        if opts.get('enable_color_decimation_filter', False) is not False:
            raise ValueError(f'{path}: NV12 requires enable_color_decimation_filter=false')
        if opts['depth_registration'] and (not opts['enable_depth'] or opts['align_mode'] != 'HW'):
            raise ValueError(f'{path}: NV12 with depth_registration requires enable_depth=true and align_mode=HW')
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
    if type(camera_tf) is not bool:
        raise ValueError(f'{path}: expected boolean publish_tf')
    return dict(camera_tf=camera_tf, socket=socket, pool_enabled=enabled and pool,
                inputs=sorted(inputs), default='nv12' if pool else 'raw',
                color=color, depth=depth, aligned=aligned, hevc=color and pool and compute['hevc'])


def check_camera_mounts(services, socket, path):
    # prepare_camera_directory creates this host directory; the socket need not exist yet.
    directory = '/run/aether-camera'
    if str(Path(socket).parent) != directory or str(Path(socket)) != socket or '\0' in socket:
        raise ValueError(f'{path}: nv12_socket must be directly under {directory} for joint deployment')
    for role in ('robot_core', 'vision'):
        volumes = [v for v in services[role]['volumes'] if v['target'] in (directory, socket)]
        if (len(volumes) != 1 or volumes[0]['target'] != directory
                or volumes[0].get('type') != 'bind' or volumes[0].get('source') != directory
                or volumes[0].get('read_only', False) != (role == 'vision')):
            raise ValueError(f'{path}: nv12_socket needs shared {directory} (Core rw, Vision ro), check {role}')
    if not services['robot_core'].get('user') or services['robot_core']['user'] != services['vision'].get('user'):
        raise ValueError(f'{path}: nv12_socket requires matching Core and Vision UID:GID')


def configured_modes(path, params):
    """Check the wire vocabulary only. Each SDK validates its own kinematics."""
    modes = params.get('control_modes') if isinstance(params, dict) else None
    if (not isinstance(modes, list) or not modes
            or any(mode not in ('steering', 'crab', 'pivot') for mode in modes)
            or len(set(modes)) != len(modes)):
        raise ValueError(f'{path}: expected nonempty unique control_modes (steering, crab, pivot)')
    return modes


def mini_interface(path, params):
    if (not isinstance(params, dict) or params.get('chassis_type') != '4WD'
            or 'model_code' in params):
        raise ValueError(f'{path}: expected a 4WD SocketCAN profile without model_code')
    name = params.get('can_interface')
    if not isinstance(name, str) or not re.fullmatch('can[0-9]{1,12}', name):
        raise ValueError(f'{path}: invalid CAN interface')
    approvals = ('vehicle_verified', 'safety_verified', 'calibration_verified')
    if (any(type(params.get(k)) is not bool for k in (*approvals, 'enable_tx'))
            or params.get('replay_file') or params.get('use_sim_time', False) is not False
            or params.get('body_estop_only') is not True or params.get('body_estop_configured') != 1
            or params.get('remote_estop_button_configured') != 0):
        raise ValueError(f'{path}: invalid MINI live profile or safety circuit')
    if params['enable_tx'] and not all(params[k] for k in approvals):
        raise ValueError(f'{path}: MINI TX requires vehicle, safety and calibration approval')
    return name, params['enable_tx']


def check_mini_readonly(path):
    """Validate the exact parameter file handed to a live diagnostic node."""
    profile = mapping(path)
    section = profile.get('ranger_mini_sdk')
    if set(profile) != {'ranger_mini_sdk'} or not isinstance(section, dict):
        raise ValueError(f'{path}: expected only ranger_mini_sdk')
    configured_modes(path, section.get('ros__parameters'))
    name, tx = mini_interface(path, section.get('ros__parameters'))
    if tx:
        raise ValueError('MINI diagnostic entries require a read-only SDK profile')
    check_can(name, tx=False)


def check_can(name, tx=False, root=Path('/sys/class/net')):
    """Inspect the configured receiver without changing link state or sending frames."""
    import socket
    import subprocess
    candidates = []
    for net in root.glob('can*'):
        device = (net / 'device').resolve()
        if (device / 'driver').resolve().name == 'gs_usb' and all(
                (device.parent / key).read_text().strip().lower() == value
                for key, value in (('idVendor', '1d50'), ('idProduct', '606f'))):
            candidates.append(net.name)
    if candidates != [name]:
        raise ValueError(f'Expected one gs_usb 1d50:606f on {name}, found {candidates}')
    info = subprocess.check_output(['ip', '-details', 'link', 'show', 'dev', name],
                                   text=True, timeout=3)
    flags = re.search(r'^\d+: ' + re.escape(name) + r': <([^>]*)>', info)
    modes = re.search(r'\bcan(?: <([^>]*)>)? state ERROR-ACTIVE\b', info)
    options = (modes[1] or '').split(',') if modes else []
    if (not flags or 'UP' not in flags[1].split(',') or not modes
            or ('LISTEN-ONLY' in options) == tx or 'LOOPBACK' in options
            or not re.search(r'\bbitrate\s+500000\b', info)):
        mode = 'active' if tx else 'LISTEN-ONLY'
        raise ValueError(f'{name}: expected UP, ERROR-ACTIVE, {mode}, 500000 bit/s without loopback')
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as probe:
        probe.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, b'')
        probe.bind((name,))


def resolve_hardware(package, env, table_path, registry):
    kind, expected = registered_vehicle(registry, env.get('AETHER_VEHICLE_TYPE'))
    if package.name != expected:
        raise ValueError(f'AETHER_VEHICLE_TYPE={kind} requires {expected}, got {package.name}')
    config = package / 'robot_core/config'
    try:
        table = mapping(table_path)
        manifest = ET.parse(package / 'package.xml')
        if manifest.findtext('name') != expected:
            raise ValueError(f'{package}: expected package {expected}')
        entries = manifest.findall('export/aether_hardware')
        if len(entries) != 1 or entries[0].get('profile') != kind:
            raise ValueError(f'{package}: expected hardware profile {kind}')
        profile = table['profiles'][kind]
        kit = kind + '_sensor_kit'
        mounts = profile['mounts']
        if (mounts['package'] != kit or mounts['launch'] != kit + '.launch.py'
                or mounts['urdf'] != kit + '.urdf.xacro'):
            raise ValueError(f'{table_path}: {kind} requires its own {kit} package, launch and Xacro')
        ids = model_ids(table, profile, env)
        hw = {role: table[role][ids[role + '_model']] for role in ('lidar', 'imu', 'camera')}
        hw['compute'], hw['backend'] = compute_profile(table, ids['compute_model'])
        drive = dict(profile['drive'])
        chassis = drive['chassis_type']
        if 'chassis_types' in table:
            raise ValueError(f'{table_path}: remove obsolete chassis_types, model_code belongs to the serial drive')
        sdk = kind + '_sdk'
        if (drive['package'] != sdk or drive['config'] != sdk + '.yaml'
                or drive['launch'] != sdk + '.launch.py'):
            raise ValueError(f'{table_path}: {kind} requires its own {sdk} package, config and launch')
        if drive['package'] == 'track_sdk' and chassis != 'diff_t':
            raise ValueError(f'{table_path}: track_sdk requires diff_t')
        # Check the installed device file here as well as in host preflight.
        # Direct ROS launch also runs this resolver, without validate().
        path = config / 'devices' / drive['config']
        params = mapping(path)[sdk]['ros__parameters']
        drive['control_modes'] = configured_modes(path, params)
        if params.get('chassis_type') != chassis:
            raise ValueError(f'{path}: expected chassis_type {chassis}')
        if drive['transport'] == 'socketcan':
            if 'model_code' in drive or 'model_code' in params:
                raise ValueError(f'{path}: SocketCAN must not specify a V2 model_code')
            if (drive['package'] != 'ranger_mini_sdk' or chassis != '4WD'
                    or drive['battery_diagnostic_name'] != 'ranger_mini_sdk/can'
                    or drive['battery_hardware_id'] != 'ranger_mini_v3'):
                raise ValueError(f'{table_path}: invalid MINI drive or diagnostic source')
            drive['entry'] = 'ranger_mini'
            drive['can_interface'], drive['enable_tx'] = mini_interface(path, params)
        elif drive['transport'] == 'serial' and drive['package'] == 'track_sdk':
            drive['entry'] = 'track_drive'
            code = drive.get('model_code')
            # AETHER_MODEL_TRACK is fixed even if both YAML files agree on a wrong ID.
            if (type(code) is not int or code != 0x5A4B0001
                    or type(params.get('model_code')) is not int or params['model_code'] != code):
                raise ValueError(f'{path}: incompatible model_code for {kind}, expected 0x5A4B0001')
        else:
            raise ValueError(f'{table_path}: invalid drive transport')
        hw.update(identity=dict(vehicle_type=kind, **ids), drive=drive, mounts=profile['mounts'])
        for role in ('lidar', 'drive', 'camera'):
            if not re.fullmatch(r'[a-zA-Z0-9_-]+\.yaml', hw[role]['config']):
                raise ValueError(f'{table_path}: invalid {role} configuration file')
        for role in ('camera', 'drive', 'mounts', 'lidar'):
            if not re.fullmatch(r'[a-z][a-z0-9_]*', hw[role]['package']):
                raise ValueError(f'{table_path}: invalid {role} package')
            if role != 'lidar' and not re.fullmatch(r'[a-zA-Z0-9_-]+\.launch\.py', hw[role]['launch']):
                raise ValueError(f'{table_path}: invalid {role} launch')
        if not re.fullmatch(r'[a-zA-Z0-9_-]+\.urdf(?:\.xacro)?', hw['mounts']['urdf']):
            raise ValueError(f'{table_path}: invalid sensor URDF')
        startup = config / 'startup.yaml'
        devices = mapping(startup).get('devices')
        expected_devices = (drive['entry'], 'lidar', 'orbbec', 'sensor_kit')
        if not isinstance(devices, dict) or set(devices) != set(expected_devices):
            raise ValueError(f'{startup}: expected devices {expected_devices}')
        for name, item in devices.items():
            if not isinstance(item, dict) or item.get('startup') not in ('manual', 'auto', 'disabled'):
                raise ValueError(f'{startup}: invalid devices.{name}.startup')
        hw['devices'] = expected_devices
        if hw['drive']['package'] == 'track_sdk' and (
                hw['drive']['battery_diagnostic_name'], hw['drive']['battery_hardware_id']) != (
                    'track_sdk/serial', 'STM32'):
            raise ValueError('Invalid battery source for track_sdk')
        hw['host_interface'] = env.get('AETHER_LIDAR_HOST_INTERFACE', '')
        if hw['host_interface'] and not re.fullmatch(r'[A-Za-z0-9_][A-Za-z0-9_.-]{0,14}', hw['host_interface']):
            raise ValueError('Invalid LiDAR host interface')
        hw['cloud'] = devices['lidar']['startup'] != 'disabled'
        hw['media'] = camera_profile(config, hw['camera'], hw['compute'],
                                     devices['orbbec']['startup'] != 'disabled', ids['camera_model'],
                                     len(profile['compatible']['camera']) > 1)
        if hw['mounts'].get('camera_mount') is False and devices['orbbec']['startup'] != 'disabled':
            raise ValueError('Camera must remain disabled until the mount is calibrated')
        hw['vision_mount'] = hw['mounts'].get('camera_mount', True) and devices['sensor_kit']['startup'] != 'disabled' and hw['media']['camera_tf']
        hw['box'] = check_sources(config, hw['lidar'], hw['imu'], hw['identity']['lidar_model'])
        return hw
    except (KeyError, TypeError, ET.ParseError) as exc:
        raise ValueError(f'{package}: incomplete hardware configuration: {exc}') from exc


def source_hardware(root, package, env):
    return resolve_hardware(package, env, root / 'model/common/aether_device_launch/config/hardware.yaml',
                            root / 'model/launch/aether_vehicle_selection/package.xml')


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
    mini = hardware is not None and hardware['drive']['transport'] == 'socketcan'
    if mini:
        # Pin the full stale-command window even if package defaults change.
        limits.setdefault('command_timeout_ms', 200)
        limits.setdefault('max_future_ms', 25)
    for key, value in limits.items():
        valid = type(value) is int and 0 < value <= 2147483647 and (
            key == 'stop_dwell_ms' or (mini and key == 'command_timeout_ms'))
        if mini and key == 'max_future_ms':
            valid = type(value) is int and 0 <= value <= 225
        if not valid:
            raise ValueError(f'{path}: invalid velocity_arbiter.{key} or value type')
    if mini and limits['command_timeout_ms'] + limits['max_future_ms'] > 225:
        raise ValueError(f'{path}: command_timeout_ms + max_future_ms must not exceed 225 ms')
    return {name: {**data['shared'], **data[name]} for name in ('vehicle_gateway', 'task_executor')} | {
        'velocity_arbiter': limits}


def role_package(service):
    return vehicle_package(workspace(service), service['environment']['AETHER_VEHICLE_TYPE'])


def workspace(service):
    return Path(next(v['source'] for v in service['volumes']
                     if v['target'] == '/workspace/aether')).resolve(strict=True)


def lidar_file(core):
    root = workspace(core)
    package = root / 'model/launch' / role_package(core)
    hw = source_hardware(root, package, core['environment'])
    return package / 'robot_core/config/devices' / hw['lidar']['config']


def lidar_address(core):
    path = lidar_file(core)
    data = mapping(path)
    try:
        cidr = data['host_network']['ipv4_cidr']
        bind = data['livox']['host_ip'] if 'livox' in data else data['lidar'][0]['driver']['host_address']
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
        raise ValueError(f'{path}: host_network.ipv4_cidr / driver host IP: {exc}') from exc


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


def validate(services, installed=False, check_host=False):
    root = workspace(services['robot_core'])
    if root != workspace(services['vision']):
        raise ValueError('Both roles must use the same AETHER_WORKTREE')
    if services['robot_core']['environment']['AETHER_VEHICLE_ID'] != services['vision']['environment']['AETHER_VEHICLE_ID']:
        raise ValueError('AETHER_VEHICLE_ID mismatch')
    selected = role_package(services['robot_core'])
    if selected != role_package(services['vision']):
        raise ValueError('AETHER_VEHICLE_TYPE mismatch between roles')
    package = root / 'model/launch' / selected
    diagnostics = (
        'robot_core/launch/ranger_mini_debug.launch.py',
        'robot_core/launch/ranger_mini_paired_readonly.launch.py',
        'robot_core/config/devices/ranger_mini_arbiter.yaml',
    ) if selected == 'ranger_mini_launch' else ()
    core = package / 'robot_core'
    config = core / 'config'
    capabilities = package / 'vision/config/capabilities.yaml'
    ids = vision_features(capabilities)
    hw = source_hardware(root, package, services['robot_core']['environment'])
    devices = hw['devices']
    other = source_hardware(root, package, services['vision']['environment'])
    for key, value in hw['identity'].items():
        if other['identity'][key] != value:
            raise ValueError(f'AETHER_{key.upper()} mismatch between roles')
    if check_host and hw['media']['pool_enabled']:
        check_camera_mounts(services, hw['media']['socket'], config / 'devices' / hw['camera']['config'])
    if hw['drive']['transport'] == 'socketcan' and check_host:
        if services['robot_core'].get('network_mode') != 'host':
            raise ValueError('SocketCAN requires host networking')
        check_can(hw['drive']['can_interface'], hw['drive']['enable_tx'])
    kit = hw['mounts']
    check_mounts(root / 'model/vehicle' / kit['package'] / 'urdf' / kit['urdf'], hw)
    if not hw['host_interface']:
        raise ValueError('Set AETHER_LIDAR_HOST_INTERFACE to the dedicated Ethernet port for Airy or MID-360S')
    lidar_address(services['robot_core'])
    drive_keys = ('wheel_radius_m', 'wheel_track_m', 'standstill_wheel_rad_s')
    if hw['drive']['transport'] == 'serial':
        drive_keys += ('serial_device', 'baud_rate', 'model_code')
    for name, node, keys in (
            ('camera', hw['camera']['node'], ('enable_color', 'enable_depth', 'depth_registration')),
            ('drive', hw['drive']['package'], drive_keys)):
        path = config / 'devices' / hw[name]['config']
        section = mapping(path).get(node)
        params = section.get('ros__parameters') if isinstance(section, dict) else None
        for key in keys:
            if not isinstance(params, dict) or key not in params:
                raise ValueError(f'{path}: missing {node}.ros__parameters.{key}')
    functions = ('date_adapter', 'mola', 'mola_grid', 'mola-navigation-deskew', 'nav2')
    for name in functions:
        mapping(config / 'function' / (name + '.yaml'))
    nav2 = config / 'function/nav2.yaml'
    trees = list(behavior_trees(nav2, selected))
    source_business = business_parameters(config / 'function/business.yaml', hw)
    for name, distance in (('apriltag', 'stop'), ('qr', 'follow')):
        path = root / 'model/vision/aether_vision_control/config' / (name + '.yaml')
        data = mapping(path)
        section = data.get('/aether_vision_control')
        if (set(data) != {'/aether_vision_control'} or not isinstance(section, dict)
                or set(section) != {'ros__parameters'}):
            raise ValueError(f'{path}: expected /aether_vision_control.ros__parameters')
        params = section['ros__parameters']
        keys = {name + '_side_m', name + '_' + distance + '_m'}
        if (not isinstance(params, dict) or set(params) != keys or
                any(type(x) not in (float, int) or not math.isfinite(x) for x in params.values())):
            raise ValueError(f'{path}: expected finite numbers for {sorted(keys)}')
    for role in ('robot_core', 'vision'):
        defaults = root / 'docker' / role / 'colcon-defaults.yaml'
        packages = mapping(defaults)['build']['packages-up-to']
        if role == 'robot_core' and hw['lidar']['package'] not in packages:
            raise ValueError(f'{defaults}: selected LiDAR driver missing from packages-up-to')
        if 'aether_vehicle_selection' not in packages:
            raise ValueError(f'{defaults}: expected aether_vehicle_selection in packages-up-to')
        share = root / 'install' / role / selected / 'share' / selected
        for retired in RETIRED_ASSETS:
            old = share / retired
            if old.exists() or old.is_symlink():
                if installed:
                    raise ValueError(f'Rebuild before starting: obsolete {old}')
                print(f'[WARN] Obsolete {old} will be removed at build')
        if installed:
            prefix = root / 'install' / role
            def installed_path(path):
                if path.is_symlink() and path.readlink().is_relative_to('/workspace/aether'):
                    path = root / path.readlink().relative_to('/workspace/aether')
                if not path.is_file():
                    raise ValueError(f'Missing installed {path}')
                return path

            for pkg, asset, source in (
                    ('aether_device_launch', 'config/hardware.yaml', 'common'),
                    ('aether_vehicle_selection', 'package.xml', 'launch')):
                installed_file = installed_path(prefix / pkg / 'share' / pkg / asset)
                if installed_file.read_bytes() != (root / 'model' / source / pkg / asset).read_bytes():
                    raise ValueError(f'{installed_file}: installed hardware selection differs from source')
            if role == 'robot_core':
                driver = hw['lidar']['package']
                index = prefix / driver / 'share/ament_index/resource_index/rclcpp_components' / driver
                components = installed_path(index).read_text().splitlines()
                if not any(line.startswith(hw['lidar']['plugin'] + ';') for line in components):
                    raise ValueError(f'{index}: missing selected LiDAR component')
                for mount in (Path('urdf') / kit['urdf'], Path('launch') / kit['launch']):
                    path = installed_path(prefix / kit['package'] / 'share' / kit['package'] / mount)
                    if path.read_bytes() != (root / 'model/vehicle' / kit['package'] / mount).read_bytes():
                        raise ValueError(f'{path}: installed sensor mounts differ from source')
            assets = [role + '/' + role + '.launch.py', 'vehicle_config.py', 'package.xml',
                      'robot_core/config/startup.yaml', 'robot_core/config/function/date_adapter.yaml',
                      'robot_core/config/function/mola.yaml']
            assets += ['robot_core/config/devices/' + hw[key]['config'] for key in ('drive', 'lidar', 'camera')]
            if role == 'robot_core':
                assets += ['robot_core/config/function/business.yaml']
                assets.extend(diagnostics)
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
    paths.append(root / 'model/common/aether_device_launch/aether_device_launch/__init__.py')
    paths.extend(core / 'launch/devices' / (name + '.launch.py') for name in devices)
    paths.extend(core / 'launch/function' / (name + '.launch.py')
                 for name in ('date_adapter', 'navigation', 'mola', 'mola_grid'))
    paths.extend(package / relative for relative in trees)
    paths.extend(package / relative for relative in diagnostics)
    for path in paths:
        if not path.is_file():
            raise ValueError(f'Missing {path}')


def retired(environment):
    targets = {
        'AETHER_AIRY_CONFIG': 'startup.yaml and devices/airy.yaml',
        'AETHER_AIRY_HOST_CIDR': 'devices/airy.yaml host_network.ipv4_cidr',
        'AETHER_TRACK_CONFIG': 'devices/track_sdk.yaml',
        'AETHER_ORBBEC_ENABLED': 'startup.yaml devices.orbbec.startup',
        'AETHER_SENSOR_KIT_ENABLED': 'startup.yaml devices.sensor_kit.startup',
        'AETHER_ORBBEC_SERIAL': 'devices/orbbec.yaml serial_number',
        'ROBOT_ORBBEC_SERIAL': 'devices/orbbec.yaml serial_number',
        'AETHER_APRILTAG_SIDE_M': 'aether_vision_control/config/apriltag.yaml',
        'AETHER_QR_SIDE_M': 'aether_vision_control/config/qr.yaml',
        'AETHER_GATEWAY_CONFIG': 'function/business.yaml vehicle_gateway',
        'AETHER_TASK_EXECUTOR_CONFIG': 'function/business.yaml task_executor',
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
            package = vehicle_package(root, sys.argv[3] if len(sys.argv) > 3 else os.environ.get('AETHER_VEHICLE_TYPE'))
            if len(sys.argv) == 3:
                source_hardware(root, root / 'model/launch' / package, os.environ)
            print(package)
        except (OSError, ValueError) as error:
            sys.exit(str(error))
    else:
        retired(json.load(sys.stdin)['services']['retired']['environment'])
