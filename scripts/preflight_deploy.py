"""Read-only deployment checks for the resolved Compose model."""
import hashlib
import ipaddress
import json
import os
from pathlib import Path
import pwd
import re
import shutil
import stat
import subprocess
import sys


GIB = 1024 ** 3
REPORT_COLORS = {'PASS': 32, 'INFO': 97, 'WARN': 33}
errors = 0


def report(level, message):
    global errors
    stream = sys.stderr if level == 'BLOCK' else sys.stdout
    line = f'[{level}] {message}'
    color = REPORT_COLORS.get(level)
    if color and os.environ.get('AETHER_PREFLIGHT_COLOR') == 'true' and stream.isatty():
        line = f'\033[{color}m{line}\033[0m'
    print(line, file=stream)
    errors += level == 'BLOCK'


def command(*args):
    return subprocess.check_output(args, text=True, stderr=subprocess.DEVNULL, timeout=15)


def read_network():
    return json.loads(command('ip', '-j', 'address', 'show'))


def physical_ipv4(links, allowlist):
    result = []
    for link in links:
        name = link['ifname']
        sysfs = Path('/sys/class/net') / name
        if ((allowlist and name not in allowlist) or
                not {'UP', 'LOWER_UP'} <= set(link.get('flags', ())) or
                link.get('link_type') != 'ether' or not (sysfs / 'device').exists()):
            continue
        device = (sysfs / 'device').resolve()
        if device.name == 'gadget' or str(device).startswith('/sys/devices/virtual/'):
            continue
        for entry in link.get('addr_info', ()):
            if entry['family'] == 'inet':
                address = ipaddress.IPv4Address(entry['local'])
                if not (address.is_loopback or address.is_link_local or address.is_unspecified or
                        address.is_multicast or address.is_reserved):
                    result.append(address)
    return result


def check_port(port, addresses, running):
    existing_pids = set()
    for container in running:
        rows = command('docker', 'top', container, '-eo', 'pid').splitlines()[1:]
        existing_pids.update(row.strip() for row in rows)
    for line in command('ss', '-H', '-ltnp', f'sport = :{port}').splitlines():
        local = line.split(maxsplit=5)[3].rsplit(':', 1)[0].strip('[]')
        address = None if local == '*' else ipaddress.ip_address(local)
        common = (address is None or
                  address.is_unspecified and (address.version == 6 or any(
                      item.version == 4 for item in addresses)) or
                  address in addresses)
        if not common:
            continue
        pids = set(re.findall(r'pid=(\d+)', line))
        if not pids or not pids <= existing_pids:
            report('BLOCK', f'Gateway endpoint {local}:{port} is already in use by another process.')
    if not errors:
        report('PASS', f'Gateway TCP {port} has no conflicting listener.')


def check_foxglove_sources(root):
    bridge = root / 'model/utils/foxglove_bridge'
    for item in ('package.xml', 'CMakeLists.txt', 'manifest.cmake', 'LICENSE', 'src/main.cpp',
                 'src/bridge.cpp', 'src/message_definition_cache.cpp', 'vendor/SHA256SUMS'):
        if not (bridge / item).is_file():
            raise ValueError(f'Missing Foxglove source input: {bridge / item}')
    vendor = bridge / 'vendor'
    entries = re.findall(r'^([0-9a-f]{64})  (foxglove-[\w.-]+-aarch64-unknown-linux-gnu\.zip)$',
                         (vendor / 'SHA256SUMS').read_text(), re.MULTILINE)
    if len(entries) != 1:
        raise ValueError('Expected one ARM64 Foxglove SDK checksum in vendor/SHA256SUMS.')
    expected, name = entries[0]
    archive = vendor / name
    if archive.is_symlink() or not archive.is_file():
        raise ValueError(f'Missing local ARM64 Foxglove SDK archive: {archive}')
    digest = hashlib.sha256()
    with archive.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    if digest.hexdigest() != expected:
        raise ValueError(f'ARM64 Foxglove SDK checksum mismatch: {archive}')


def check_core_sources(root):
    """Inspect source inputs only. Nav2 may still need initialization after --check."""
    camera = Path('model/drivers/OrbbecSDK_ROS2')
    loc = Path('model/localization')
    mola = loc / 'mola'
    external = mola / 'external'
    robin = Path('3rdparty/robin-map')
    source_dirs = (
        camera, mola, loc / 'mola_lidar_odometry', loc / 'mola_state_estimation',
        mola / 'mola_metric_maps' / robin,
        mola / 'mola_viz_imgui/3rdparty/imgui', mola / 'mola_viz_imgui/3rdparty/implot',
        external / 'mp2p_icp/mp2p_icp_core' / robin,
    )
    for folder in source_dirs:
        if os.path.lexists(root / folder / '.git'):
            raise ValueError(f'Legacy submodule checkout at {folder}. Preserve local edits and use a fresh checkout.')
    for path in (
        Path('docker/robot_core/core-package-options.cmake'),
        camera / 'orbbec_camera/src/ob_camera_node.cpp', camera / 'orbbec_camera_msgs/package.xml',
        mola / 'mola_bridge_ros2/src/BridgeROS2.cpp',
        loc / 'mola_lidar_odometry/module/src/LidarOdometry_Parameters.cpp',
        loc / 'mola_state_estimation/mola_state_estimation_smoother/package.xml',
        external / 'mola_common/package.xml', external / 'mola_imu_preintegration/package.xml',
        external / 'mp2p_icp/mp2p_icp/package.xml',
        mola / 'mola_metric_maps' / robin / 'include/tsl/robin_map.h',
        external / 'mp2p_icp/mp2p_icp_core' / robin / 'include/tsl/robin_map.h',
        mola / 'mola_viz_imgui/3rdparty/imgui/imgui.cpp',
        mola / 'mola_viz_imgui/3rdparty/implot/implot.cpp',
    ):
        if not (root / path).is_file():
            raise ValueError(f'Missing Core source input: {path}')
    check_foxglove_sources(root)
    sdk = root / camera / 'orbbec_camera/SDK/arm64/lib'
    for name in ('libOrbbecSDK.so', 'libOrbbecSDK.so.2', 'extensions/depthengine/libdepthengine.so'):
        link = sdk / name
        if not link.is_symlink() or not link.is_file() or not link.resolve().is_relative_to(sdk):
            raise ValueError(f'Restore the original SDK symlink and its target: {link}')
    report('PASS', 'Core sources, ARM64 Foxglove SDK checksum and Orbbec SDK symlinks verified.')


def check_worktree(role, service, user):
    raw = next(v['source'] for v in service['volumes'] if v['target'] == '/workspace/aether')
    path = Path(raw).resolve(strict=True)
    if not path.is_dir() or not (path / 'scripts/build-workspace.sh').is_file():
        raise ValueError(f'{role} is missing its build workspace.')
    root = Path(command('runuser', '-u', user, '--', 'git', '-C', str(path),
                        'rev-parse', '--show-toplevel').strip()).resolve()
    if root != path:
        raise ValueError(f'{role} is not a checkout root.')
    command('runuser', '-u', user, '--', 'test', '-w', str(path))
    for base in ('build', 'install'):
        directory = path / base / role
        if any(directory.glob('zkxs_*')) or os.path.lexists(directory / '.zkxs-build.json'):
            raise ValueError(f'Legacy outputs under {directory}. Preserve old outputs and use a clean checkout.')
    if role == 'robot_core':
        check_core_sources(path)
    report('PASS', f'{role} checkout: {path}')
    return path


def check_space(locations):
    # Combine budgets when worktrees and Docker share one filesystem.
    filesystems = {}
    for path, gib in locations:
        device = path.stat().st_dev
        previous = filesystems.get(device, (path, 0))
        filesystems[device] = (path, previous[1] + gib)
    for path, needed in filesystems.values():
        free = shutil.disk_usage(path).free
        writable = not (os.statvfs(path).f_flag & os.ST_RDONLY)
        level = 'BLOCK' if not writable or not free else 'WARN' if free < needed * GIB else 'PASS'
        report(level, f'{path}: {free / GIB:.1f} GiB available, '
               f'{needed} GiB suggested for a cold build'
               + ('.' if writable else '; filesystem is read-only.'))


def active_shm_segments(project, host_shm):
    # A reader can map other participants' segments. Credit only a live exclusive
    # owner lock in this Compose project's Core/Vision, never stale files.
    if not project:
        return []
    try:
        rows = command('docker', 'ps', '--filter', f'label=com.docker.compose.project={project}',
                       '--format', '{{.ID}} {{.Label "com.docker.compose.service"}}')
        pids = set()
        for row in rows.splitlines():
            container, _, role = row.partition(' ')
            if role in ('robot_core', 'vision'):
                pids.update(command('docker', 'top', container, '-eo', 'pid').split()[1:])
        if not pids:
            return []
        locks = set()
        for row in Path('/proc/locks').read_text().splitlines():
            parts = row.split()
            if len(parts) >= 6 and parts[1:4] == ['FLOCK', 'ADVISORY', 'WRITE'] and parts[4] in pids:
                major, minor, inode = parts[5].split(':')
                locks.add((os.makedev(int(major, 16), int(minor, 16)), int(inode)))
        segments = {}
        for path in host_shm.glob('fastrtps_*_el'):
            if not re.fullmatch(r'fastrtps_[0-9a-fA-F]{16}_el', path.name):
                continue
            try:
                lock = path.lstat()
                if (lock.st_dev, lock.st_ino) in locks:
                    segment = path.with_name(path.name[:-3]).lstat()
                    if stat.S_ISREG(segment.st_mode):
                        segments[segment.st_dev, segment.st_ino] = segment.st_blocks * 512
            except FileNotFoundError:
                continue  # Participant shut down during inspection.
        return list(segments.values())
    except (OSError, ValueError, subprocess.SubprocessError) as error:
        report('WARN', f'Cannot verify active SHM ownership, counting free space only: {error}')
        return []


def check_dds_profiles(services, mode):
    import xml.etree.ElementTree as ET
    if mode not in ('mixed', 'udp'):
        raise ValueError('Expected mixed or udp')
    relative = 'shm/profiles.xml' if mode == 'mixed' else 'profiles.xml'
    folder = '/etc/aether/fastdds'
    domain = services['robot_core']['environment'].get('ROS_DOMAIN_ID', '')
    if not re.fullmatch(r'[0-9]{1,3}', str(domain)) or int(domain) > 232:
        report('BLOCK', 'Expected ROS_DOMAIN_ID in 0..232.')
    paths = set()
    for role in ('robot_core', 'vision'):
        service = services[role]
        env = service['environment']
        for key, expected in (('ROS_DOMAIN_ID', domain), ('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp'),
                              ('AETHER_DDS_MODE', mode),
                              ('FASTRTPS_DEFAULT_PROFILES_FILE', f'{folder}/{relative}')):
            if env.get(key) != expected:
                report('BLOCK', f'{role}: expected {key}={expected}')
        mount = next((v for v in service.get('volumes', []) if v.get('target') == folder), {})
        if service.get('network_mode') != 'host' or not mount.get('source') or not mount.get('read_only'):
            report('BLOCK', f'{role}: expected host network and read-only {folder} mount')
            continue
        paths.add((Path(mount['source']) / relative).resolve())
    if len(paths) != 1:
        report('BLOCK', 'Both roles must mount the same Fast DDS XML.')
        return
    path = paths.pop()
    try:
        xml = ET.parse(path)
        for tag in xml.iter():
            tag.tag = tag.tag.split('}')[-1]
        rtps, = xml.findall(".//participant[@is_default_profile='true']/rtps")
        if mode == 'mixed':
            types = {item.findtext('transport_id'): item.findtext('type')
                     for item in xml.findall('.//transport_descriptor')}
            used = {types[item.text] for item in rtps.findall('userTransports/transport_id')}
            if used != {'SHM', 'UDPv4'} or rtps.findtext('useBuiltinTransports') != 'false':
                raise ValueError('expected SHM and UDPv4')
        elif rtps.findtext('builtinTransports') != 'UDPv4' or rtps.find('userTransports') is not None:
            raise ValueError('expected only UDPv4')
    except (OSError, ET.ParseError, ValueError, KeyError) as exc:
        report('BLOCK', f'Invalid {mode} Fast DDS XML {path}: {exc}')


def check_dds_shm(services, project=None):
    check_dds_profiles(services, 'mixed')
    for role in ('robot_core', 'vision'):
        service = services[role]
        if service.get('network_mode') != 'host' or service.get('ipc') != 'host':
            report('BLOCK', f'{role} needs host networking and host IPC in mixed DDS mode.')
        if any(mount.split(':', 1)[0] == '/dev/shm' for mount in (service.get('tmpfs') or ())):
            report('BLOCK', f'{role} still has a private /dev/shm tmpfs.')
        mount = next((item for item in service.get('volumes', [])
                      if item.get('target') == '/dev/shm'), {})
        if (mount.get('type') != 'bind' or mount.get('source') != '/dev/shm'
                or mount.get('read_only')):
            report('BLOCK', f'{role} needs a writable bind mount from host /dev/shm.')
    user = services['robot_core'].get('user')
    if not user or user != services['vision'].get('user'):
        report('BLOCK', 'Mixed DDS services must use matching configured users.')

    host_shm = Path('/dev/shm')
    free = shutil.disk_usage(host_shm).free
    readonly = os.statvfs(host_shm).f_flag & os.ST_RDONLY
    mib = 1024 ** 2
    fallback = 'Set AETHER_DDS_MODE=udp in the deployment env and rerun deploy --check.'
    raw_count = services['robot_core'].get('environment', {}).get('AETHER_DDS_SHM_PARTICIPANTS', '16')
    if not re.fullmatch(r'[1-9][0-9]{0,3}', str(raw_count)):
        report('BLOCK', f'AETHER_DDS_SHM_PARTICIPANTS must be an integer from 1 to 9999. {fallback}')
        return
    # A 64 MiB transport creates a ~67 MiB file on the target. Reserve space
    # for port metadata per participant and one shared safety margin.
    segments = active_shm_segments(project, host_shm)
    count = max(int(raw_count), len(segments))
    per_participant_mib = 68
    required_mib = count * per_participant_mib + 64
    credit = sum(min(size, per_participant_mib * mib) for size in segments)
    shortfall = required_mib * mib - free - credit
    budget = (f'Host /dev/shm free {free / mib:.1f} MiB, active project segments '
              f'{len(segments)} ({credit / mib:.1f} MiB credited), '
              f'budget {required_mib} MiB ({count} x {per_participant_mib} + 64 MiB)')
    if readonly:
        report('BLOCK', f'Host /dev/shm is read-only. {fallback}')
    elif shortfall > 0:
        report('BLOCK', f'{budget}, shortfall {(shortfall + mib - 1) // mib} MiB. {fallback}')
    else:
        report('PASS', budget)


def check_preview_topic(environment):
    topic = environment.get('AETHER_POINTCLOUD_PREVIEW_TOPIC')
    if topic and not re.fullmatch(r'(?:~/|/)?[A-Za-z_][A-Za-z0-9_]*(?:/[A-Za-z_][A-Za-z0-9_]*)*', topic):
        raise ValueError('Invalid AETHER_POINTCLOUD_PREVIEW_TOPIC. Use a literal ROS topic '
                         'such as /lidar/points_filtered or unset the override.')


def check_configuration(services, running, build_images, dds_mode, project=None):
    if project in ('zkxs', 'zkxs-dev-robot-core', 'zkxs-dev-vision'):
        raise ValueError('Use a new Compose project for Aether OS.')
    if dds_mode == 'mixed':
        check_dds_shm(services, project)
    else:
        check_dds_profiles(services, dds_mode)
    core = services['robot_core']
    environment = core['environment']
    check_preview_topic(environment)
    user = environment['AETHER_DEPLOY_USER']
    vehicle = environment['AETHER_VEHICLE_ID']
    if not re.fullmatch(r'[a-z_][a-z0-9_-]*', user):
        raise ValueError('Invalid deployment user.')
    if not re.fullmatch(r'[A-Za-z0-9_.-]{1,64}', vehicle) or vehicle in {'.', '..'}:
        raise ValueError('Invalid vehicle ID.')
    account = pwd.getpwnam(user)
    if not account.pw_uid or not re.fullmatch(r'/[A-Za-z0-9_./-]+', account.pw_dir):
        raise ValueError('Deployment requires a non-root user with an absolute home path.')
    from vehicle_identity import check_identity, check_previous_identity
    if not Path('/etc/aether/robot-core.env').exists():
        check_previous_identity(core, account.pw_dir)
    check_identity(core, account.pw_dir)
    report('PASS', f'Vehicle {vehicle}: no conflict with deployed identity or task journal.')
    value = environment.get('AETHER_NAVIGATION_MAP_FILE')
    if value and not Path(value).is_absolute():
        raise ValueError('AETHER_NAVIGATION_MAP_FILE must be an absolute container path.')
    port = int(environment['AETHER_GATEWAY_PORT'])
    if not 1024 <= port <= 65535:
        raise ValueError('Gateway port must be between 1024 and 65535.')
    if core.get('network_mode') != 'host':
        raise ValueError('Gateway address binding requires host networking.')

    roles = ('robot_core', 'vision')
    worktrees = {role: check_worktree(role, services[role], user) for role in roles}
    info = json.loads(command('docker', 'info', '--format', '{{json .}}'))
    from compute_backend import resolve
    hw, backend = resolve(services)
    report('INFO', f"Compute {hw['identity']['compute_model']}: {hw['compute']['backend']}")
    backend.check_host(info, report)
    locations = [(worktrees['robot_core'], 12), (worktrees['vision'], 6)]
    if build_images != 'none' or any(
        subprocess.run(['docker', 'image', 'inspect', services[role]['image']],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode
        for role in roles
    ):
        locations.append((Path(info['DockerRootDir']), 8))
    check_space(locations)

    gateway_listeners(environment, port, running)


def gateway_listeners(environment, port, running, *, startup=False):
    links = read_network()
    interfaces = environment.get('AETHER_GATEWAY_INTERFACES', '').strip()
    allowed = [item.strip() for item in interfaces.split(',')] if interfaces else []
    if any(not re.fullmatch(r'[A-Za-z0-9_][A-Za-z0-9_.-]{0,14}', name) for name in allowed):
        raise ValueError('AETHER_GATEWAY_INTERFACES must contain valid interface names.')
    setting = environment['AETHER_GATEWAY_ADDRESSES'].strip()
    detected = physical_ipv4(links, allowed if setting == 'auto' else [])
    if setting == 'auto':
        addresses = {ipaddress.ip_address('127.0.0.1'), *detected}
        if not detected:
            report('WARN', 'No eligible LAN IPv4 address yet. Gateway will wait on loopback.')
    else:
        values = [part.strip() for part in setting.split(',')]
        if not 1 <= len(values) <= 8:
            raise ValueError('Configure one to eight fixed addresses, or use auto.')
        addresses = {ipaddress.ip_address(value) for value in values}
        if len(addresses) != len(values) or any(
            item.is_unspecified or item.is_multicast for item in addresses
        ):
            raise ValueError('Gateway fixed addresses must be distinct specific unicast addresses.')
        assigned = {ipaddress.ip_address(item['local']) for link in links
                    for item in link.get('addr_info', ())}
        if not startup and any(item not in assigned and not (
            item.version == 4 and item.is_loopback or item == ipaddress.ip_address('::1')
        ) for item in addresses):
            raise ValueError('A fixed gateway address is not assigned to this host.')
        if allowed:
            report('WARN', 'AETHER_GATEWAY_INTERFACES only applies in auto mode.')
    report('PASS', 'Gateway initial addresses: ' + ', '.join(sorted(map(str, addresses))))
    check_port(port, addresses, running)


def main():
    try:
        if sys.argv[1:2] == ['--runtime']:
            from vehicle_config import validate
            model = json.load(sys.stdin)
            from compute_backend import resolve
            resolve(model['services'])
            validate(model['services'], installed=True, check_host=True)
            if 'robot_core' in sys.argv[3:]:
                running = command('docker', 'ps', '-q', '--filter',
                                  'label=com.docker.compose.project=' + model['name'],
                                  '--filter', 'label=com.docker.compose.service=robot_core').split()
                env = model['services']['robot_core']['environment']
                gateway_listeners(env, int(env['AETHER_GATEWAY_PORT']), running, startup=True)
            if sys.argv[2] == 'mixed':
                check_dds_shm(model['services'], model.get('name'))
            else:
                check_dds_profiles(model['services'], sys.argv[2])
            return bool(errors)
        if sys.argv[1:] == ['--shm-only']:
            model = json.load(sys.stdin)
            check_dds_shm(model['services'], model.get('name'))
            return bool(errors)
        _, config, build_images, dds_mode, *running = sys.argv
        with open(config) as stream:
            model = json.load(stream)
        from vehicle_config import validate
        validate(model['services'], check_host=True)
        check_configuration(model['services'], running, build_images, dds_mode, model.get('name'))
    except (OSError, KeyError, ValueError, OverflowError, TypeError, StopIteration, subprocess.SubprocessError) as error:
        report('BLOCK', f'Could not validate deployment configuration: {error}')
    if not (shutil.which('avahi-daemon') or Path('/usr/sbin/avahi-daemon').is_file()) or subprocess.run(
        ['/usr/bin/python3', '-c', 'import dbus'], stderr=subprocess.DEVNULL
    ).returncode:
        report('WARN', 'Avahi or python3-dbus unavailable. Enter the vehicle address manually.')
    elif subprocess.run(['systemctl', 'is-active', '--quiet', 'avahi-daemon.service']).returncode:
        report('WARN', 'Avahi is inactive. Automatic discovery requires the host Avahi service.')
    else:
        report('PASS', 'Avahi and its D-Bus client are available.')
    return bool(errors)


if __name__ == '__main__':
    sys.exit(main())
