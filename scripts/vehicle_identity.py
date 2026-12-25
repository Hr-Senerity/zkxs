"""Read-only vehicle ownership checks, before stopping services or provisioning."""
from contextlib import closing
import json
import os
from pathlib import Path, PurePosixPath
import re
import sqlite3
import subprocess


DEFAULT_JOURNAL = '/workspace/aether/maps/task_executor/state.cbor'
MAX_BYTES = 32 * 1024 * 1024  # Journal::load


def _match(requested, owner, source):
    if not isinstance(owner, str) or not re.fullmatch(r'[A-Za-z0-9_.-]{1,64}', owner) or owner in ('.', '..'):
        raise ValueError(f'Invalid vehicle ID in {source}')
    if owner != requested:
        raise ValueError(f'Vehicle ID conflict with {source}. Restore AETHER_VEHICLE_ID={owner}. '
                         'Reassignment requires an explicit device reset by an administrator.')


def _journal_data(data):
    """Only definite-length maps, integers, text and binary as emitted by Journal::save."""
    view = memoryview(data)
    pos = 0

    def take(size):
        nonlocal pos
        if pos + size > len(view):
            raise ValueError('truncated CBOR')
        pos += size
        return view[pos - size:pos]

    def read(depth):
        tag = take(1)[0]
        kind, n = divmod(tag, 32)
        if n >= 28:
            raise ValueError('unsupported CBOR length')
        if n >= 24:
            n = int.from_bytes(take(1 << (n - 24)), 'big')
        if kind == 0:
            return n
        if kind == 1:
            return -1 - n
        if kind == 2:
            return take(n)
        if kind == 3:
            return bytes(take(n)).decode('utf-8')
        if kind != 5 or depth > 2 or n > (4096 if depth == 1 else 32):
            raise ValueError('unsupported journal structure')
        result = {}
        for _ in range(n):
            key = read(depth + 1)
            if not isinstance(key, str) or key in result:
                raise ValueError('invalid journal key')
            result[key] = read(depth + 1)
        return result

    result = read(0)
    if pos != len(view) or not isinstance(result, dict) or result.get('schema') not in (1, 2, 3, 4):
        raise ValueError('unsupported journal schema or trailing data')
    return result


def _task_owner(blob):
    # All four TaskStatus schemas start with a string vehicle_id after the CDR header.
    if not isinstance(blob, memoryview) or len(blob) < 10 or bytes(blob[:2]) not in (b'\x00\x00', b'\x00\x01'):
        raise ValueError('invalid TaskStatus CDR header')
    length = int.from_bytes(blob[4:8], 'little' if blob[1] else 'big')
    if not 2 <= length <= 65 or len(blob) < 8 + length or blob[7 + length] != 0:
        raise ValueError('invalid TaskStatus vehicle ID')
    return bytes(blob[8:7 + length]).decode('ascii')


def _check_journal(path, vehicle):
    if path.is_symlink():
        raise ValueError(f'Task journal must not be a symlink: {path}')
    if not path.exists():
        return
    if not path.is_file() or path.stat().st_size > MAX_BYTES:
        raise ValueError(f'Invalid task journal path or size: {path}')
    try:
        with path.open('rb') as stream:
            data = stream.read(MAX_BYTES + 1)
        if len(data) > MAX_BYTES:
            raise ValueError('oversized journal')
        journal = _journal_data(data)
        tasks, latest = journal.get('tasks'), journal.get('latest_id')
        if not isinstance(tasks, dict) or not isinstance(latest, str) or (latest and latest not in tasks):
            raise ValueError('invalid tasks or latest_id')
        for blob in tasks.values():
            _match(vehicle, _task_owner(blob), 'task journal')
    except ValueError as exc:
        raise ValueError(f'Cannot verify {path}: {exc}') from exc


def _journal_path(core):
    name = PurePosixPath(core['environment'].get('AETHER_TASK_STATE_FILE') or DEFAULT_JOURNAL)
    if not name.is_absolute() or '..' in name.parts:
        raise ValueError('Invalid absolute AETHER_TASK_STATE_FILE')
    # Use the most specific container mount. Never interpret a container path as a host path.
    mounts = [v for v in core['volumes'] if name.is_relative_to(v['target'])]
    mount = max(mounts, key=lambda v: len(v['target']), default=None)
    if not mount or mount['type'] != 'bind' or mount.get('read_only'):
        raise ValueError('AETHER_TASK_STATE_FILE needs a writable host bind mount')
    base = Path(mount['source']).resolve()
    path = base / name.relative_to(mount['target'])
    if path == base or path.parent.resolve() != path.parent:
        raise ValueError('Task journal needs a stable mount without symlinked parents')
    return path


def _installed_vehicle(env_file, legacy=False):
    # Use Compose's own dotenv semantics without inheriting the new vehicle override.
    model = 'services:\n  identity:\n    image: scratch\n    environment:\n      ID: "${AETHER_VEHICLE_ID:-aether-001}"\n'
    if legacy:
        model = model.replace('AETHER_VEHICLE_ID:-aether-001', 'ZKXS_VEHICLE_ID:-zkxs-001')
    proc = subprocess.run(
        ['docker', 'compose', '-p', 'aether-identity', '--env-file', str(env_file),
         '-f', '-', 'config', '--format', 'json'], input=model, text=True,
        env={k: v for k, v in os.environ.items() if not k.startswith(('AETHER_', 'ZKXS_', 'COMPOSE_'))},
        capture_output=True, check=True, timeout=15)
    return json.loads(proc.stdout)['services']['identity']['environment']['ID']


def _gateway(directory, vehicle):
    db = directory / 'gateway.sqlite3'
    if db.is_symlink():
        raise ValueError(f'Invalid gateway database path: {db}')
    if not db.exists():
        return
    try:
        with closing(sqlite3.connect(db.as_uri() + '?mode=ro', uri=True, timeout=1)) as conn:
            row = conn.execute("SELECT value FROM config WHERE key='vehicle_id'").fetchone()
    except sqlite3.Error as exc:
        raise ValueError(f'Cannot read gateway identity in {db}: {exc}') from exc
    _match(vehicle, row[0] if row else None, db)


def check_previous_identity(core, home, config_dir=Path('/etc/zkxs'),
                            state_file=Path('/var/lib/zkxs/deployment.json')):
    # Old receipts identify the vehicle, never the new build or its readiness.
    vehicle = core['environment']['AETHER_VEHICLE_ID']
    if state_file.exists():
        state = json.loads(state_file.read_text())
        if state['vehicle_id'] is not None or state['status'] == 'SUCCESS':
            _match(vehicle, state['vehicle_id'], state_file)
    installed = config_dir / 'robot-core.env'
    if installed.exists():
        _match(vehicle, _installed_vehicle(installed, legacy=True), installed)
    connect = config_dir / 'connect-runtime.env'
    if connect.exists():
        paths = [line.partition('=')[2] for line in connect.read_text().splitlines()
                 if line.startswith('ZKXS_CONNECT_HOST_DIR=')]
        if len(paths) != 1 or Path(paths[0]) != Path(home) / 'connect' / vehicle:
            raise ValueError(f'Previous identity at {connect} differs. Restore original deployment user and ID.')


def check_identity(core, home, *, config_dir=Path('/etc/aether'),
                   state_file=Path('/var/lib/aether/deployment.json')):
    env = core['environment']
    vehicle = env['AETHER_VEHICLE_ID']
    _match(vehicle, vehicle, 'target configuration')
    bound = None
    if state_file.exists():
        state = json.loads(state_file.read_text(encoding='utf-8'))
        if (not isinstance(state, dict) or 'vehicle_id' not in state or
                state.get('status') not in ('SUCCESS', 'FAILED', 'DEPLOYING')):
            raise ValueError(f'Invalid deployment identity in {state_file}')
        bound = state['vehicle_id']
        if bound is not None or state['status'] == 'SUCCESS':
            _match(vehicle, bound, state_file)
    installed = config_dir / 'robot-core.env'
    if installed.exists():
        _match(vehicle, _installed_vehicle(installed), installed)
    connect = config_dir / 'connect-runtime.env'
    target = Path(home) / 'connect' / vehicle
    if connect.exists():
        paths = [line.partition('=')[2] for line in connect.read_text(encoding='utf-8').splitlines()
                 if line.startswith('AETHER_CONNECT_HOST_DIR=')]
        if len(paths) != 1 or not Path(paths[0]).is_absolute():
            raise ValueError(f'Invalid gateway identity directory in {connect}')
        directory = Path(paths[0])
        _match(vehicle, directory.name, connect)
        if directory != target:
            raise ValueError(f'Gateway directory differs from {connect}. Restore the deployment user.')
    elif bound is None and not installed.exists() and target.parent.is_dir():
        # A pre-state checkout can be removed while the original pairing survives.
        for directory in target.parent.iterdir():
            if directory != target and (directory / 'gateway.sqlite3').is_file():
                _match(vehicle, directory.name, directory / 'gateway.sqlite3')
    _gateway(target, vehicle)
    if not (target / 'gateway.sqlite3').exists():
        workspace = next(v['source'] for v in core['volumes'] if v['target'] == '/workspace/aether')
        legacy = env.get('AETHER_GATEWAY_LEGACY_DIR') or Path(workspace) / 'maps/vehicle_gateway'
        _gateway(Path(legacy), vehicle)
    _check_journal(_journal_path(core), vehicle)
