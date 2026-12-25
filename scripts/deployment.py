"""Deployment receipts, container drift and read-only maintenance evidence."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

STATE = Path('/var/lib/aether/deployment.json')
ROLES = ('robot_core', 'vision')
KEYS = ('AETHER_VEHICLE_TYPE', 'AETHER_LIDAR_MODEL', 'AETHER_IMU_MODEL',
        'AETHER_CAMERA_MODEL', 'AETHER_COMPUTE_MODEL')


def save(path, obj):
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, delete=False) as stream:
        json.dump(obj, stream, sort_keys=True)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(stream.name, path)
    fd = os.open(path.parent, os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def read(path):
    return json.loads(path.read_text())


def digest(obj):
    return hashlib.sha256(json.dumps(obj, sort_keys=True).encode()).hexdigest()


def docker(*args):
    return subprocess.check_output(['docker', *args], text=True, timeout=20).strip()


def image_id(service):
    return docker('image', 'inspect', '--format', '{{.Id}}', service['image'])


def selection(env):
    return {key: env[key] for key in KEYS}


def device_policy(services, *, projected=False):
    if __package__:
        from .compute_backend import resolve
    else:
        from compute_backend import resolve
    hw, backend = resolve(services)
    return backend.device_policy(hw['backend'], services['robot_core'], projected=projected)


def snapshot(model, *, projected=False):
    from vehicle_config import workspace, role_package
    services = model['services']
    core = services['robot_core']
    root = workspace(core)
    package = role_package(core)
    selected = selection(core['environment'])
    config = {}
    for role in ROLES:
        service = services[role]
        if selection(service['environment']) != selected:
            raise ValueError('Hardware mismatch between roles')
        # Build context and default DDS source live under the checkout during
        # prepare and under /opt/aether at runtime. Compare the actual XML bytes.
        service = dict(service)
        service.pop('build', None)
        volumes = []
        for mount in service['volumes']:
            if mount['target'] == '/etc/aether/fastdds':
                profile = Path(service['environment']['FASTRTPS_DEFAULT_PROFILES_FILE'])
                xml = Path(mount['source']) / profile.relative_to(mount['target'])
                mount = dict(mount, source=hashlib.sha256(xml.read_bytes()).hexdigest())
            volumes.append(mount)
        config[role] = dict(service, volumes=volumes)
    # Keep the real Compose model intact for Docker and container drift checks.
    # Only the verified backend device numbers are boot-local.
    config['devices'] = device_policy(services, projected=projected)
    rules = config['robot_core']['device_cgroup_rules']
    config['robot_core']['device_cgroup_rules'] = [r for r in rules if ':*' in r]
    files = [root / 'docker/aether.env', root / 'model/common/aether_device_launch/config/hardware.yaml',
             root / 'model/launch/aether_vehicle_selection/package.xml']
    for role in ROLES:
        files.append(root / 'docker' / role / 'colcon-defaults.yaml')
        files.extend(sorted((root / 'model/launch' / package / role / 'config').rglob('*.*')))
    config['files'] = {str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest()
                       for p in files if p.is_file() and p.suffix in ('.env', '.yaml', '.xml')}
    config['project'] = model['name']
    return {'device_policy_version': 1, 'project': model['name'], 'selection': selected, 'package': package,
            'target_id': core['environment']['AETHER_VEHICLE_ID'], 'config_digest': digest(config)}


def refreshed_digest(model, expected):
    current = digest(snapshot(model))
    if current != expected:
        include = '/usr/src/jetson_multimedia_api/include'
        mounts = model['services']['robot_core']['volumes']
        added = [v for v in mounts if v['target'] == include]
        if (len(added) != 1 or added[0]['type'] != 'bind' or added[0]['source'] != include
                or not added[0].get('read_only') or added[0].get('bind', {}).get('create_host_path')):
            raise ValueError('Unexpected VIC mount change')
        mounts.remove(added[0])
        if digest(snapshot(model)) != expected:
            raise ValueError('Other inputs changed while installing VIC')
    return current


def drift(service, info, image):
    problems = []
    cfg = info['Config']
    host = info['HostConfig']
    env = dict(line.split('=', 1) for line in cfg['Env'] if '=' in line)
    problems.extend(k for k, value in service['environment'].items() if value != env.get(k))
    if image != info['Image']:
        problems.append('image')
    if cfg['User'] != service['user'] or cfg['Cmd'] != service['command']:
        problems.append('user/command')
    if host['NetworkMode'] != service['network_mode'] or host['Runtime'] != service['runtime']:
        problems.append('network/runtime')
    if (host['IpcMode'] == 'host') != (service.get('ipc') == 'host'):
        problems.append('IPC')
    if sorted(host.get('DeviceCgroupRules') or []) != sorted(service.get('device_cgroup_rules', [])):
        problems.append('device rules')
    if set(host.get('GroupAdd') or []) != set(map(str, service.get('group_add', []))):
        problems.append('groups')
    actual = {v['Destination']: (v['Source'], not v['RW']) for v in info['Mounts'] if v['Type'] == 'bind'}
    wanted = {v['target']: (v['source'], v.get('read_only', False)) for v in service['volumes']}
    for dest in set(actual) | set(wanted):
        if actual.get(dest) != wanted.get(dest):
            problems.append(dest)
    return sorted(problems)


def inspect_role(project, role):
    ids = docker('ps', '-aq', '--no-trunc', '--filter', 'label=com.docker.compose.project=' + project,
                 '--filter', 'label=com.docker.compose.service=' + role).split()
    if not ids:
        return None
    if len(ids) != 1:
        raise ValueError(f'{role}: multiple containers, check for abandoned builds')
    info = json.loads(docker('inspect', ids[0]))[0]
    if info['Config']['Labels'].get('com.docker.compose.oneoff', '').lower() == 'true':
        raise ValueError(f'{role}: unfinished one-off build, inspect before retry')
    return info


def check_container(model, role, action, before=None):
    service = model['services'][role]
    info = inspect_role(model['name'], role)
    if action == 'stopped':
        if info and (info['State']['Running'] or info['State']['Restarting']):
            raise ValueError(f'{role} still running')
        return
    if action == 'report':
        for volume in service['volumes']:
            if (volume['target'] == '/etc/aether/fastdds' and
                    Path(volume['source']) == Path(__file__).resolve().parents[1] / 'config/fastdds'):
                volume['source'] = '/opt/aether/config/fastdds'
    reasons = ['missing']
    if info:
        try:
            image = image_id(service)
        except subprocess.CalledProcessError:
            if action != 'report':
                raise
            image = None  # Missing target image is a build reason, not a stop failure.
        reasons = drift(service, info, image)
    if action == 'report':
        print(f'[INFO] {role}: incremental build; ' +
              ('create/recreate: ' + ', '.join(reasons) if reasons else 'container matches'))
        return
    if action == 'launch':
        if info and (info['State']['Running'] or info['State']['Restarting']):
            if reasons or info['State']['Status'] != 'running':
                raise ValueError(f'{role}: active container drift {reasons}; stop safely before starting')
            return 'keep'
        if info and reasons:
            return 'replace'
        if info and before and info['Config']['Labels'].get('com.docker.compose.config-hash') == before[0]:
            return 'reuse'
        return 'start'  # Let Compose reconcile any remaining service configuration changes.
    if reasons:
        raise ValueError(f'{role}: {reasons}; use full deployment/start')
    if action == 'before':
        print(info['Id'], info['State']['StartedAt'])
    elif action == 'after':
        if info['State']['Status'] != 'running':
            raise ValueError(f'{role} did not start')
        if before and (info['Id'] != before[0] or info['State']['StartedAt'] == before[1]):
            raise ValueError(f'{role}: expected restart of the existing container')


def maintenance():
    # Run only inside the previous Core. Never issue a mutation or grant.
    import rclpy
    from aether_task_executor.srv import GetTask
    from aether_velocity_arbiter.msg import ArbiterStatus
    rclpy.init()
    node = rclpy.create_node('deployment_probe', start_parameter_services=False)
    samples = []
    topic = '/control/arbiter_status'
    node.create_subscription(ArbiterStatus, topic, lambda msg: samples.append(msg), 1)
    get = node.create_client(GetTask, '/aether_task_executor/get')
    if not get.wait_for_service(timeout_sec=4):
        raise ValueError('Cannot confirm previous Task state')
    end = time.monotonic() + 1
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.05)
    owners = sum(any(name == '/aether_task_executor/get' for name, _ in
                     node.get_service_names_and_types_by_node(n, ns))
                 for n, ns in node.get_node_names_and_namespaces() if n == 'aether_task_executor')
    if node.count_publishers(topic) != 1 or owners != 1:
        raise ValueError('Missing or ambiguous Task/arbiter')
    future = get.call_async(GetTask.Request(vehicle_id=os.environ['AETHER_VEHICLE_ID']))
    rclpy.spin_until_future_complete(node, future, timeout_sec=2)
    result = future.result() if future.done() else None
    if not result or (result.task.status not in (5, 6, 7) if result.found else result.error_code != 'NOT_FOUND'):
        raise ValueError('Active or unknown task')
    rclpy.spin_once(node, timeout_sec=.1)
    if not samples:
        raise ValueError('No arbiter samples')
    last = samples[-1]
    age = time.time_ns() - last.stamp.sec * 1000000000 - last.stamp.nanosec
    if not 0 <= age < 250000000 or last.state != last.LOCKED or last.source != 0:
        raise ValueError('Arbiter not freshly locked without authorization')
    if not node.count_publishers('/control/drive_safety') and not any(m.health_fresh for m in samples):
        sys.exit(75)
    if not last.health_fresh or not last.standstill_confirmed:
        raise ValueError('No fresh standstill confirmation')


def receipt(root, role):
    return root / 'install' / role / '.aether-build.json'


def attest(role, batch, package):
    from ament_index_python.packages import get_package_share_path
    from vehicle_config import source_hardware
    root = Path('/workspace/aether')
    prefix = root / 'install' / role
    hw = source_hardware(root, root / 'model/launch' / package, os.environ)
    packages = [package, 'aether_device_launch', 'aether_vehicle_selection']
    if role == 'robot_core':
        packages.extend(hw[k]['package'] for k in ('drive', 'mounts', 'lidar', 'camera'))
        packages.extend(['aether_vehicle_gateway', 'aether_task_executor', 'aether_velocity_arbiter'])
    else:
        packages.append('aether_vision_control')
    for name in packages:
        if get_package_share_path(name) != prefix / name / 'share' / name:
            raise ValueError(f'{role}: unexpected package prefix for {name}')
    entry = get_package_share_path(package) / role / (role + '.launch.py')
    compile(entry.read_bytes(), str(entry), 'exec')
    save(receipt(root, role), {'batch': batch, 'role': role, 'package': package,
                             'selection': selection(os.environ)})


def verify_receipt(model, state, role):
    from vehicle_config import workspace
    root = workspace(model['services'][role])
    path = receipt(root, role)
    if path.is_symlink() or read(path) != {
            'role': role, **{key: state[key] for key in ('package', 'batch', 'selection')}}:
        raise ValueError(f'{role}: no matching build receipt')
    for item in ('setup.bash', state['package'] + '/share/' + state['package'] + '/' + role + '/' + role + '.launch.py'):
        path = root / 'install' / role / item
        if path.is_symlink() and path.readlink().is_relative_to('/workspace/aether'):
            path = root / path.readlink().relative_to('/workspace/aether')
        if not path.is_file():
            raise ValueError(f'Missing installation: {path}')


def check(state, model, roles=ROLES, *, completed=True, projected=False):
    if state.get('device_policy_version') != 1:
        raise ValueError('Legacy device receipt; run a full deploy once')
    if completed and (state['status'] != 'SUCCESS' or state['vehicle_id'] != state['target_id']):
        raise ValueError('Deployment incomplete. Run a full deploy')
    for key, value in snapshot(model, projected=projected).items():
        if state[key] != value:
            raise ValueError(f'{key} changed; run a full deploy')
    for role in roles:
        if image_id(model['services'][role]) != state['images'][role]:
            raise ValueError(f'{role}: image changed; run a full deploy')
        if state['roles'][role] != 'VERIFIED':
            raise ValueError(f'{role}: deployment not verified')
        verify_receipt(model, state, role)


def main(action, *args):
    if action == 'maintenance':
        return maintenance()
    if action == 'attest':
        return attest(*args)
    if action in ('fail', 'stage'):
        state = read(STATE)
        if state['status'] != 'DEPLOYING' or state['batch'] != args[0]:
            raise ValueError('Wrong deployment transaction')
        if action == 'fail':
            state.update(status='FAILED', error='command or signal exit ' + args[1])
            if state['stage'] in ROLES:
                state['roles'][state['stage']] = 'FAILED'
        else:
            state.update(stage=args[1])
        save(STATE, state)
        return
    model = json.load(sys.stdin)
    if action == 'compile-model':
        # Only build-time mounts. No real device tree, socket pool, gateway
        # identity, USB projection or runtime directories on first install.
        for service in model['services'].values():
            service['volumes'] = [v for v in service['volumes'] if v['target'] not in
                                  ('/dev', '/run/aether-camera', '/run/aether-nx-resources',
                                   '/var/lib/aether/gateway')]
        print(json.dumps(model).replace('$', '$$'))
    elif action == 'refresh-vic':
        print(refreshed_digest(model, args[0]))
    elif action == 'snapshot':
        print(digest(snapshot(model)))
    elif action == 'bootstrap':
        import pwd
        env = model['services']['robot_core']['environment']
        user = pwd.getpwnam(env['AETHER_DEPLOY_USER'])
        print(f"AETHER_CONNECT_HOST_DIR={user.pw_dir}/connect/{env['AETHER_VEHICLE_ID']}")
        print(f'AETHER_CONNECT_UID={user.pw_uid}')
        print(f'AETHER_CONNECT_GID={user.pw_gid}')
    elif action == 'begin':
        previous, batch, revision = args
        if STATE.exists():
            previous = read(STATE).get('vehicle_id')
        info = snapshot(model)
        if previous and previous != info['target_id']:
            raise ValueError('Bound vehicle ID mismatch')
        save(STATE, dict(info, vehicle_id=previous or None, batch=batch, revision=revision,
                         status='DEPLOYING', stage='stop', roles=dict.fromkeys(ROLES, 'PENDING')))
    elif action == 'build':
        state = read(STATE)
        if state['batch'] != args[0] or state['status'] != 'DEPLOYING':
            raise ValueError('Not deploying')
        state.update(snapshot(model), images={k: image_id(model['services'][k]) for k in ROLES})
        save(STATE, state)
    elif action in ('verified', 'success'):
        state = read(STATE)
        if state['batch'] != args[0] or state['status'] != 'DEPLOYING':
            raise ValueError('Not deploying')
        if action == 'verified':
            role = args[1]
            state['roles'][role] = 'VERIFIED'
            check(state, model, [role], completed=False)
        else:
            check(state, model, completed=False)
            state.update(status='SUCCESS', stage='complete', vehicle_id=state['target_id'])
        save(STATE, state)
    elif action in ('check', 'launch', 'runtime'):
        projected = action == 'launch' or (action == 'runtime' and 'robot_core' in args)
        check(read(STATE), model, projected=projected)
        if action == 'launch':
            hashes = dict(line.split() for line in args[0].splitlines())
            for role in ROLES:
                print(role, check_container(model, role, 'launch', (hashes[role],)))
    elif action in ('stopped', 'report', 'before', 'after'):
        check_container(model, args[0], action, args[1:])
    elif action == 'active':
        for role in ROLES:
            item = inspect_role(model['name'], role)
            if item and item['State']['Running']:
                print(item['Id'] if role == 'robot_core' else 'vision')
                break
    elif action == 'old':
        print(model['services']['robot_core']['environment']['AETHER_VEHICLE_ID'])
    else:
        raise ValueError('Invalid deployment action')


if __name__ == '__main__':
    try:
        main(*sys.argv[1:])
    except (KeyError, TypeError, ValueError, OSError, subprocess.SubprocessError) as error:
        sys.exit(f'[BLOCK] {error}. Verify deployment; retry sudo bash scripts/deploy.sh.')
