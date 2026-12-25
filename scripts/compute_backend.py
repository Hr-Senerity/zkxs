"""Resolve deployment and build inputs. Backend implementations are fixed imports."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

if __package__:
    from . import jetson_vic, vehicle_config as vehicle
else:
    import jetson_vic
    import vehicle_config as vehicle


IMPLEMENTATIONS = {'jetson_r36': jetson_vic}


def selected(root, env):
    package = vehicle.vehicle_package(root, env.get('AETHER_VEHICLE_TYPE'))
    hw = vehicle.source_hardware(root, root / 'model/launch' / package, env)
    return hw, IMPLEMENTATIONS[hw['compute']['backend']]


def resolve(services, *, dev=False):
    core = services['robot_core']
    root = vehicle.workspace(core)
    hw, backend = selected(root, core['environment'])
    spec = hw['backend']
    roles = ('robot_core',) if dev else ('robot_core', 'vision')
    for role in roles:
        runtime = spec['runtimes'][role]
        service = services[role]
        if vehicle.workspace(service) != root:
            raise ValueError('Different worktrees between roles')
        for key, value in hw['identity'].items():
            field = 'AETHER_' + key.upper()
            if service['environment'].get(field) != value:
                raise ValueError(f'{role}: {field} mismatch between roles')
        if service.get('platform') != spec['platform'] or service.get('runtime') != runtime:
            raise ValueError(f'{role}: expected {spec["platform"]} and runtime {runtime}')
        if not service.get('image'):
            raise ValueError(f'{role}: missing image')
        if service.get('privileged') or service.get('cap_add'):
            raise ValueError(f'{role}: elevated container privileges are not allowed')
        backend.check_role(role, service)
    return hw, backend


def main(action, *args):
    if action in ('build', 'headers', 'verify'):
        hw, backend = selected(Path.cwd(), os.environ)
        required = backend.requires_conversion(hw)
        if action == 'build':
            flag = 'on' if required else 'off'
            if args and args[0] != flag:
                raise ValueError('Deployment and local camera build requirements differ')
            print(flag)
        elif not required:
            raise ValueError('Camera requirements changed during the build')
        elif action == 'headers':
            for name in backend.HEADERS:
                print(backend.INCLUDE / name)
        else:
            backend.verify_build(Path(args[0]))
        return

    services = json.load(sys.stdin)['services']
    hw, backend = resolve(services, dev=action == 'dev-overlay')
    if action in ('overlay', 'dev-overlay'):
        overlay = {role: {'platform': hw['backend']['platform'], 'runtime': runtime}
                   for role, runtime in hw['backend']['runtimes'].items() if role in services}
        overlay['robot_core'].update(backend.overlay(hw['backend']))
        print(json.dumps({'services': overlay}))
    elif action == 'image-inputs':
        role, = args
        root = vehicle.workspace(services[role])
        context = root / 'docker' / role
        paths = [context / 'Dockerfile']
        paths.extend(context / name for name in backend.image_inputs(role))
        if role == 'robot_core':
            paths.append(root / 'model/utils/foxglove_bridge/package.xml')
        checksum = hashlib.sha256()
        for path in paths:
            checksum.update(path.read_bytes())
        print(checksum.hexdigest())
    elif action == 'images':
        for role, image in zip(('robot_core', 'vision'), args, strict=True):
            platform = subprocess.check_output(
                ['docker', 'image', 'inspect', '--format', '{{.Os}}/{{.Architecture}}', image],
                text=True, timeout=15).strip()
            if platform != hw['backend']['platform']:
                raise ValueError(f'{role}: image {image} targets {platform}, expected {hw["backend"]["platform"]}')
    elif action == 'required':
        print('on' if backend.requires_conversion(hw) else 'off')
    elif action in ('check', 'prepare', 'update'):
        if backend.requires_conversion(hw):
            backend.require_host()
            backend.ensure(action)
    else:
        raise ValueError('Invalid backend action')


if __name__ == '__main__':
    try:
        main(*sys.argv[1:])
    except (OSError, ValueError, TypeError, KeyError, StopIteration, subprocess.SubprocessError) as error:
        sys.exit(f'[BLOCK] {error}')
