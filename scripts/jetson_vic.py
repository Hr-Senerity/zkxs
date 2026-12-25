"""Jetson R36 host, runtime mounts and VIC build prerequisites. No ROS imports."""
import json
import os
import stat
from pathlib import Path
import re
import subprocess
import sys

if __package__:
    from .vehicle_config import role_package, source_hardware, workspace
else:
    from vehicle_config import role_package, source_hardware, workspace


RUNTIME = 'nvidia-l4t-multimedia'
API = 'nvidia-l4t-jetson-multimedia-api'
INCLUDE = Path('/usr/src/jetson_multimedia_api/include')
LIB = Path('/usr/lib/aarch64-linux-gnu/nvidia')
HEADERS = ('nvbufsurface.h', 'nvbufsurftransform.h')
LIBRARIES = ('libnvbufsurface.so', 'libnvbufsurftransform.so')
READ_ONLY = ['-o', 'Dir::Cache::pkgcache=', '-o', 'Dir::Cache::srcpkgcache=']


def require_host():
    release = Path('/etc/nv_tegra_release')
    if os.uname().machine != 'aarch64' or not release.is_file():
        raise ValueError('Expected an ARM64 Jetson host for jetson_r36')
    return release


def check_host(info, report):
    release = require_host()
    if (re.match(r'^#\s+R36\s', release.read_text()) and
            'VERSION_ID="22.04"' in Path('/etc/os-release').read_text().splitlines()):
        report('PASS', 'ARM64 Jetson Linux R36, Ubuntu 22.04')
    else:
        report('WARN', 'Host differs from the validated Jetson Linux R36 / Ubuntu 22.04 baseline.')
    if not info.get('Runtimes', {}).get('nvidia'):
        raise ValueError('Docker has no NVIDIA runtime. Install/configure NVIDIA Container Toolkit.')
    report('PASS', 'Docker NVIDIA runtime registered.')


def check_role(role, service):
    env = service['environment']
    if role == 'vision' and (env.get('NVIDIA_VISIBLE_DEVICES') != 'all' or
                             env.get('NVIDIA_DRIVER_CAPABILITIES') != 'compute,utility'):
        raise ValueError('Vision requires NVIDIA compute,utility access')


def image_inputs(role):
    return ('jetson-runtime.sha256',) if role == 'vision' else ()


DEV = Path('/dev')
SYS_CHAR = Path('/sys/dev/char')
USB_RULES = ('c 166:* rw', 'c 188:* rw', 'c 81:* rw', 'c 189:* rw')


def devices(spec, projection=None):
    """The path is policy. The kernel device number is only valid for this boot."""
    nodes = ['nvmap', 'host1x-fence', 'dri/renderD128', 'nvgpu/igpu0/ctrl']
    if spec['encoder'] == 'nvenc':
        nodes.append('v4l2-nvenc')
    result = {}
    for name in nodes:
        path = DEV / name
        if path.resolve() != path:
            raise ValueError(f'Unexpected symlink: {path}')
        try:
            info = path.lstat()
        except FileNotFoundError:
            if projection and os.path.lexists(projection / name):
                raise ValueError(f'Stale device projection: {name}')
            continue
        if not stat.S_ISCHR(info.st_mode):
            raise ValueError(f'Expected a character device: {path}')
        number = f'{os.major(info.st_rdev)}:{os.minor(info.st_rdev)}'
        # Some R36 boards expose NVENC through a fixed null placeholder.
        placeholder = name == 'v4l2-nvenc' and number == '1:3'
        expected = 'null' if placeholder else name
        uevent = (SYS_CHAR / number / 'uevent').read_text().splitlines()
        if [line for line in uevent if line.startswith('DEVNAME=')] != ['DEVNAME=' + expected]:
            raise ValueError(f'Kernel identity mismatch: {path} ({number})')
        if projection:
            target = projection / name
            if target.resolve() != target or not os.path.samestat(info, target.lstat()):
                raise ValueError(f'Invalid device projection: {target}')
        result[name] = (f'c {number} rw', dict(uid=info.st_uid, gid=info.st_gid,
                        mode=stat.S_IMODE(info.st_mode), fixed='1:3' if placeholder else None))
    return result


def device_policy(spec, core, *, projected=False):
    """Check the actual Compose rules before replacing any runtime numbers."""
    projection = None
    if projected:
        mount, = [v for v in core['volumes'] if v['target'] == '/dev']
        projection = Path(mount['source'])
        if (mount['type'] != 'bind' or not mount.get('read_only') or
                not re.fullmatch(r'/dev/aether-robot-core-dev(-[A-Za-z0-9_.]+)?', str(projection)) or
                projection.resolve() != projection or not projection.is_dir()):
            raise ValueError('Invalid Core /dev bind')
    nodes = devices(spec, projection)
    expected = [*USB_RULES, *(rule for rule, _ in nodes.values())]
    if sorted(core.get('device_cgroup_rules', [])) != sorted(expected):
        raise ValueError('Core device rules differ from verified host devices; retry after udev settles')
    return {name: identity for name, (_, identity) in nodes.items()}


def overlay(spec):
    # Re-evaluate at each invocation, including immediately after installing VIC headers.
    core = {}
    nodes = devices(spec)
    if nodes:
        core['device_cgroup_rules'] = [rule for rule, _ in nodes.values()]
    if 'dri/renderD128' in nodes:
        gid = nodes['dri/renderD128'][1]['gid']
        if gid:
            core['group_add'] = [str(gid)]
    include, libs = str(INCLUDE), str(LIB)
    plugins = "/usr/lib/aarch64-linux-gnu/libv4l/plugins/nv"
    for source, target in ((include, include), (libs, libs), (plugins, plugins), (libs, "/opt/aether-jetson")):
        if Path(source).is_dir():
            core.setdefault("volumes", []).append(dict(type="bind", source=source,
                target=target, read_only=True, bind=dict(create_host_path=False)))
    return core


def verify_build(build):
    for package in ('aether_nv12_frame', 'orbbec_camera'):
        if 'USE_NV_VIC:BOOL=ON' not in (build / package / 'CMakeCache.txt').read_text().splitlines():
            raise ValueError(f'{package} was built without required Jetson VIC support')


def requires_conversion(hw):
    # The camera checks VIC support even if RGB is initially switched off.
    return hw['backend']['conversion'] == 'vic' and hw['media']['pool_enabled']


def required(core):
    env = core['environment']
    root = workspace(core)
    hw = source_hardware(root, root / 'model/launch' / role_package(core), env)
    return requires_conversion(hw)


def run(*args):
    result = subprocess.run(args, check=True, text=True, stdout=subprocess.PIPE,
                            env=dict(os.environ, LC_ALL='C', DEBIAN_FRONTEND='noninteractive'))
    return result.stdout


def installed_version(package):
    try:
        status = run('dpkg-query', '-W', '-f=${db:Status-Status} ${Version}', package).strip()
    except subprocess.CalledProcessError as error:
        if error.returncode == 1:
            return None
        raise
    if not status.startswith('installed '):
        return None
    return status.split()[1]


def available(version):
    listing = run('apt-cache', *READ_ONLY, 'madison', API)
    return any(len(row) >= 3 and row[1].strip() == version
               for row in (line.split('|') for line in listing.splitlines()))


def verify_plan(output, version):
    # Refuse removals, upgrades/downgrades, unrelated pending configuration
    # and any other NVIDIA packages. New generic dependencies are allowed.
    installs = set()
    for line in output.splitlines():
        if line.startswith(('Remv ', 'Purg ')):
            raise ValueError(f'Unsafe VIC dependency change: {line}')
        if not line.startswith('Inst '):
            continue
        match = re.match(r'^Inst (\S+)(?: \[([^\]]+)\])? \(([^ )]+)', line)
        if not match:
            raise ValueError(f'Cannot verify APT action: {line}')
        package, previous, target = match.groups()
        name = package.split(':')[0]
        if name == API:
            if target != version or previous not in (None, version):
                raise ValueError(f'Unexpected VIC package version: {line}')
        elif previous or name.startswith(('nvidia-', 'libnvidia-', 'cuda-', 'tensorrt')):
            raise ValueError(f'Unsafe VIC dependency change: {line}')
        installs.add(name)
    if API not in installs or any(line.split()[1].split(':')[0] not in installs
                                  for line in output.splitlines() if line.startswith('Conf ')):
        raise ValueError('Unexpected or incomplete APT transaction for VIC')


def ensure(mode):
    if mode not in ('prepare', 'check', 'update'):
        raise ValueError('Unknown VIC deployment mode')
    missing = [name for name in LIBRARIES if not (LIB / name).is_file()]
    if missing:
        raise ValueError(f'VIC runtime missing in {LIB}: {missing}. Repair the Jetson runtime first.')
    version = installed_version(RUNTIME)
    if not version:
        raise ValueError(f'Cannot determine installed {RUNTIME} version')
    present = installed_version(API)
    if present and present != version:
        raise ValueError(f'{API} {present} differs from runtime {version}. Refusing to replace it.')
    if all((INCLUDE / name).is_file() for name in HEADERS):
        print(f'[PASS] VIC headers and NvBuf libraries present, {RUNTIME}={version}')
        return
    package = f'{API}={version}'
    if mode == 'update':
        raise ValueError('VIC headers missing. Run a full deployment.')
    if not available(version):
        if mode == 'check':
            raise ValueError(f'{package} not in current APT index. Full deploy will refresh and retry.')
        run('apt-get', 'update')
        if not available(version):
            raise ValueError(f'No matching {package} after APT refresh. Refusing another version.')
    args = ['--no-remove', '--no-install-recommends', '--no-upgrade']
    if present:
        args.append('--reinstall')
    args.extend(['install', package])
    verify_plan(run('apt-get', *READ_ONLY, '--simulate', *args), version)
    if mode == 'check':
        print(f'[WARN] VIC headers missing. Full deploy can install {package}. No changes made.')
        return
    print(f'[INFO] Installing {package}', flush=True)
    run('apt-get', '-y', *args)
    if (installed_version(RUNTIME) != version or installed_version(API) != version
            or not all((INCLUDE / name).is_file() for name in HEADERS)
            or not all((LIB / name).is_file() for name in LIBRARIES)):
        raise ValueError(f'VIC prerequisite check failed after installing {package}')
    print(f'[PASS] Verified {package} and unchanged runtime')


if __name__ == '__main__':
    try:
        mode, config = sys.argv[1:]
        with open(config) as stream:
            needs_vic = required(json.load(stream)['services']['robot_core'])
        if mode == 'required':
            print('on' if needs_vic else 'off')
        elif needs_vic:
            require_host()
            ensure(mode)
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as error:
        sys.exit(f'[BLOCK] {error}')
