"""Read-only Jetson deployment checks for the resolved Compose model."""
import ipaddress
import json
import os
from pathlib import Path
import pwd
import re
import shutil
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
    if color and os.environ.get('ZKXS_PREFLIGHT_COLOR') == 'true' and stream.isatty():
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


def check_worktree(role, service, user):
    raw = next(v['source'] for v in service['volumes'] if v['target'] == '/workspace/zkxs')
    path = Path(raw).resolve(strict=True)
    if not path.is_dir() or not (path / 'scripts/build-workspace.sh').is_file():
        raise ValueError(f'{role} is missing its build workspace.')
    root = Path(command('runuser', '-u', user, '--', 'git', '-C', str(path),
                        'rev-parse', '--show-toplevel').strip()).resolve()
    if root != path:
        raise ValueError(f'{role} is not a checkout root.')
    command('runuser', '-u', user, '--', 'test', '-w', str(path))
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


def check_dds_shm(services):
    mixed_profile = '/etc/zkxs/fastdds/shm/profiles.xml'
    roles = ('robot_core', 'vision')
    profile_key = 'FASTRTPS_DEFAULT_PROFILES_FILE'
    for role in roles:
        service = services[role]
        if service.get('environment', {}).get(profile_key) != mixed_profile:
            report('BLOCK', f'{role} must load the same mixed Fast DDS profile.')
        dds_mount = next((item for item in service.get('volumes', [])
                          if item.get('target') == '/etc/zkxs/fastdds'), {})
        relative_profile = Path(mixed_profile).relative_to('/etc/zkxs/fastdds')
        if not dds_mount.get('source') or not (Path(dds_mount['source']) / relative_profile).is_file():
            report('BLOCK', f'{role} is missing {relative_profile} in its mounted Fast DDS config.')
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
    if readonly or not free:
        report('BLOCK', 'Host /dev/shm is read-only or has no free space.')
    else:
        report('PASS', f'Host /dev/shm currently has {free / (1024 ** 2):.1f} MiB free.')


def check_configuration(services, running, build_images, dds_mode):
    if dds_mode == 'mixed':
        check_dds_shm(services)
    core = services['robot_core']
    environment = core['environment']
    user = environment['ZKXS_DEPLOY_USER']
    vehicle = environment['ZKXS_VEHICLE_ID']
    if not re.fullmatch(r'[a-z_][a-z0-9_-]*', user):
        raise ValueError('Invalid deployment user.')
    if not re.fullmatch(r'[A-Za-z0-9_.-]{1,64}', vehicle) or vehicle in {'.', '..'}:
        raise ValueError('Invalid vehicle ID.')
    account = pwd.getpwnam(user)
    if not account.pw_uid or not re.fullmatch(r'/[A-Za-z0-9_./-]+', account.pw_dir):
        raise ValueError('Deployment requires a non-root user with an absolute home path.')
    for key in ('ZKXS_GATEWAY_CONFIG', 'ZKXS_TASK_EXECUTOR_CONFIG', 'ZKXS_TRACK_CONFIG',
                'ZKXS_AIRY_CONFIG', 'ZKXS_NAVIGATION_MAP_FILE'):
        value = environment.get(key)
        if value and not Path(value).is_absolute():
            raise ValueError(f'{key} must be an absolute container path.')
    port = int(environment['ZKXS_GATEWAY_PORT'])
    if not 1024 <= port <= 65535:
        raise ValueError('Gateway port must be between 1024 and 65535.')
    if core.get('network_mode') != 'host':
        raise ValueError('Gateway address binding requires host networking.')

    roles = ('robot_core', 'vision')
    worktrees = {role: check_worktree(role, services[role], user) for role in roles}
    info = json.loads(command('docker', 'info', '--format', '{{json .}}'))
    if not info.get('Runtimes', {}).get('nvidia'):
        report('BLOCK', 'Docker has no NVIDIA runtime. Install/configure NVIDIA Container Toolkit.')
    else:
        report('PASS', 'Docker NVIDIA runtime registered.')
    locations = [(worktrees['robot_core'], 12), (worktrees['vision'], 6)]
    if build_images != 'none' or any(
        subprocess.run(['docker', 'image', 'inspect', services[role]['image']],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode
        for role in roles
    ):
        locations.append((Path(info['DockerRootDir']), 8))
    check_space(locations)

    links = read_network()
    interfaces = environment.get('ZKXS_GATEWAY_INTERFACES', '').strip()
    allowed = [item.strip() for item in interfaces.split(',')] if interfaces else []
    if any(not re.fullmatch(r'[A-Za-z0-9_][A-Za-z0-9_.-]{0,14}', name) for name in allowed):
        raise ValueError('ZKXS_GATEWAY_INTERFACES must contain valid interface names.')
    setting = environment['ZKXS_GATEWAY_ADDRESSES'].strip()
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
        if any(item not in assigned and not (
            item.version == 4 and item.is_loopback or item == ipaddress.ip_address('::1')
        ) for item in addresses):
            raise ValueError('A fixed gateway address is not assigned to this host.')
        if allowed:
            report('WARN', 'ZKXS_GATEWAY_INTERFACES only applies in auto mode.')
    report('PASS', 'Gateway initial addresses: ' + ', '.join(sorted(map(str, addresses))))
    check_port(port, addresses, running)


def main():
    _, config, build_images, dds_mode, *running = sys.argv
    try:
        with open(config) as stream:
            services = json.load(stream)['services']
        check_configuration(services, running, build_images, dds_mode)
    except (OSError, KeyError, ValueError, StopIteration, subprocess.SubprocessError) as error:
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
