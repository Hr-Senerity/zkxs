"""Restart an idle isolated motion fixture without replacing its TLS or pairing identity."""

import argparse
from contextlib import closing
import os
from pathlib import Path
import re
import shutil
import signal
import sqlite3
import subprocess
import sys
import tempfile
import time
import uuid

from client import Client
from live_gateway import provision, wait_https


def prior_fixture(root):
    candidates = []
    for entry in Path('/proc').iterdir():
        if not entry.name.isdecimal():
            continue
        try:
            cmd = (entry / 'cmdline').read_bytes().decode().rstrip('\0').split('\0')
        except (OSError, UnicodeError):
            continue
        if len(cmd) >= 4 and cmd[1].endswith('/localization_modes.py') and '--directory' in cmd:
            at = cmd.index('--directory')
            if cmd[at + 1:at + 2] == [str(root)]:
                candidates.append(entry)
    if len(candidates) != 1:
        raise RuntimeError('Could not identify exactly one isolated motion fixture')
    return candidates[0]


def confirm_idle(root, client, vehicle):
    identity = root / 'identity'
    observer = 'restart-observer-' + uuid.uuid4().hex[:12]
    ticket = provision(identity, observer, 'observer', client.port)
    body = {key: ticket[key] for key in ('vehicle_id', 'terminal_id', 'pairing_code')}
    token = client.request('POST', '/pair', 200, body)['access_token']
    try:
        state = client.request('GET', '/state', 200, token=token)
        if (state['vehicle_id'] != vehicle or state['active_task'] or state['mode'] == 'SWITCHING' or
                state['control']['holder_terminal_id'] is not None or
                state['safety']['velocity_source'] != 'NONE' or not state['safety']['standstill_confirmed']):
            raise RuntimeError('The isolated motion fixture still has active work')
    finally:
        tool = Path(__file__).resolve().parents[1] / 'scripts/gateway_identity.py'
        subprocess.run([sys.executable, str(tool), '--directory', str(identity), 'revoke', '--terminal', observer],
                       check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', required=True, type=Path)
    parser.add_argument('--bind', required=True)
    parser.add_argument('--serve-s', type=int, required=True)
    args = parser.parse_args()
    root = args.root.resolve()
    if not re.fullmatch(r'/tmp/zkxs-p0p1-serve-[a-z0-9-]+/[ab]', str(root)):
        parser.error('Expected the isolated A or B fixture path')
    if not re.fullmatch(r'192\.168\.[0-9]{1,3}\.[0-9]{1,3}', args.bind) or not 60 <= args.serve_s <= 3600:
        parser.error('Expected a test LAN address and a bounded serving interval')
    pin = (root / 'fingerprint').read_text().strip()
    slot = root.name
    port, domain = {'a': (18470, '196'), 'b': (18471, '198')}[slot]
    vehicle = 'zkxs-p0p1-' + slot
    client = Client(port, pin)
    process = prior_fixture(root)
    confirm_idle(root, client, vehicle)
    os.umask(0o077)
    identity = root / 'identity'
    backup = Path(tempfile.mkdtemp(dir=root, prefix='.identity-restart-'))
    stop_sent = False
    restored = False
    try:
        for item in ('private-key.pem', 'certificate.pem'):
            shutil.copy2(identity / item, backup / item)
        database = 'gateway.sqlite3'
        with closing(sqlite3.connect((identity / database).as_uri() + '?mode=ro', uri=True)) as source:
            with closing(sqlite3.connect(backup / database)) as target:
                source.backup(target)
        os.kill(int(process.name), signal.SIGTERM)
        stop_sent = True
        deadline = time.monotonic() + 30.
        while process.exists():
            if time.monotonic() >= deadline:
                raise RuntimeError('Previous fixture did not stop')
            time.sleep(.2)
        for item in ('private-key.pem', 'certificate.pem', database):
            shutil.copy2(backup / item, identity / item)
        restored = True
    finally:
        if not stop_sent or restored:
            shutil.rmtree(backup)

    fixture = Path(__file__).resolve().with_name('localization_modes.py')
    args_run = [sys.executable, str(fixture), '--resume-fixture', '--directory', str(root),
                '--rig-path', '/workspace/zkxs/build/robot_core/_connect_phase1', '--fixture-guard',
                '--bind', args.bind, '--port', str(port), '--vehicle', vehicle,
                '--serve-s', str(args.serve_s)]
    env = dict(os.environ, ROS_DOMAIN_ID=domain, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    with (root / 'restart.log').open('w') as output:
        child = subprocess.Popen(args_run, env=env, stdout=output, stderr=subprocess.STDOUT,
                                 stdin=subprocess.DEVNULL, start_new_session=True)
    (root / 'restart.pid').write_text(str(child.pid) + '\n')
    wait_https(client)
    print(f'HTTPS_READY vehicle={vehicle} retained_fingerprint=true', flush=True)


if __name__ == '__main__':
    main()
