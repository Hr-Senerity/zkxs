"""Resolve Jetson build images without changing Docker's registry settings."""

import json
from pathlib import Path
import re
import subprocess
import sys

from preflight_deploy import report


BASE_ARGS = {
    'robot_core': ('ROS_BASE_IMAGE', 'RUST_BASE_IMAGE'),
    'vision': ('ROS_BASE_IMAGE', 'UBUNTU_BASE_IMAGE'),
}
MIRRORS = ('docker.m.daocloud.io', 'm.daocloud.io/docker.io')
HUB_ALIASES = (*MIRRORS, 'docker.io', 'registry-1.docker.io', 'index.docker.io', 'mirror.gcr.io')
HUB_DIGESTS = {
    'library/ros:jazzy-ros-base-noble': 'sha256:00b8d47a6e6384a2834e3d01fa87ae767876543baa574f2d64a75c04ea33c698',
    'library/ubuntu:24.04': 'sha256:73b999393d07f2bf65a40373778a44dc9a6d54ad7718d29247d8ff9413c4d6a8',
    'library/rust:1.94.0-bookworm': 'sha256:365468470075493dc4583f47387001854321c5a8583ea9604b297e67f01c5a4f',
}


def fallback_sources(reference):
    name, _, digest = reference.partition('@')
    for alias in HUB_ALIASES:
        if name.startswith(f'{alias}/'):
            name = name.removeprefix(f'{alias}/')
            break
    if '/' not in name:
        name = f'library/{name}'
    repository = name.split(':', 1)[0]
    if repository not in ('library/ros', 'library/ubuntu', 'library/rust'):
        return ()
    digest = digest if '@' in reference else HUB_DIGESTS.get(name, '')
    if not re.fullmatch(r'sha256:[0-9a-f]{64}', digest):
        return ()
    return tuple(f'{mirror}/{name}@{digest}' for mirror in MIRRORS)


def image_metadata(reference, *options):
    args = ('docker', 'buildx', 'imagetools', 'inspect', *options, reference)
    try:
        result = subprocess.run(args, capture_output=True, text=True, timeout=12)
        if result.returncode == 0:
            return json.loads(result.stdout), ''
        error = result.stderr.strip().splitlines()
        return None, error[-1] if error else 'registry metadata unavailable'
    except subprocess.TimeoutExpired:
        return None, 'registry probe timed out after 12 s'
    except json.JSONDecodeError:
        return None, 'invalid registry metadata'


def is_arm64(platform):
    return platform.get('os') == 'linux' and platform.get('architecture') == 'arm64'


def probe(reference):
    try:
        local = subprocess.run(
            ('docker', 'image', 'inspect', '--format', '{{.Os}}/{{.Architecture}}', reference),
            capture_output=True, text=True, timeout=5,
        )
        if local.returncode == 0 and local.stdout.strip() == 'linux/arm64':
            return True, 'local Linux ARM64 image'
    except subprocess.TimeoutExpired:
        pass

    manifest, error = image_metadata(reference, '--raw')
    if not isinstance(manifest, dict):
        return False, error or 'invalid registry manifest'
    if 'manifests' in manifest:
        arm64 = any(is_arm64(entry.get('platform') or {}) for entry in manifest['manifests'])
    elif 'config' in manifest:
        # A single-image manifest stores the platform in its image configuration.
        config, error = image_metadata(reference, '--format', '{{json .Image}}')
        if not isinstance(config, dict):
            return False, error or 'could not verify image platform'
        arm64 = is_arm64(config)
    else:
        return False, 'unsupported registry manifest'
    if arm64:
        return True, 'Linux ARM64 registry manifest reachable'
    return False, 'no Linux ARM64 image in registry metadata'


def main(config, output, check_only, build_roles):
    services = json.loads(Path(config).read_text(encoding='utf-8'))['services']
    tested = {}
    overrides = []
    all_required_resolved = True
    for role in BASE_ARGS if check_only == 'true' else build_roles:
        required = role in build_roles
        for arg in BASE_ARGS[role]:
            reference = services[role]['build']['args'][arg]
            selected = None
            sources = dict.fromkeys((reference, *fallback_sources(reference)))
            for candidate in sources:
                if candidate not in tested:
                    tested[candidate] = probe(candidate)
                    available, message = tested[candidate]
                    report('PASS' if available else 'WARN', f'{candidate}: {message}')
                if tested[candidate][0]:
                    selected = candidate
                    break
            if selected is None:
                message = f'{role} cannot resolve {arg}. Set it to a reachable Linux ARM64 image in docker/aether.env before building.'
                report('BLOCK' if required else 'WARN', message)
                all_required_resolved = all_required_resolved and not required
            elif selected != reference:
                report('WARN', f'{role} fallback for {arg}: {selected}')
                if required:
                    overrides.append(f'{role}\t{arg}\t{selected}\n')
    if not all_required_resolved:
        return 2
    Path(output).write_text(''.join(overrides), encoding='utf-8', newline='\n')
    return 0


if __name__ == '__main__':
    config, output, check_only, *build_roles = sys.argv[1:]
    sys.exit(main(config, output, check_only, build_roles))
