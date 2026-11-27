"""Provide narrow, local-only fixture operations over the owner-controlled SSH link."""

import argparse
import json
from pathlib import Path
import re
import sqlite3
import subprocess
import sys
import time
import uuid

from client import Client
from live_gateway import fixture_code, fixture_database, fixture_session


def renew_isolated_code(root, terminal, port, host):
    identity = root / 'identity'
    database = (identity / 'gateway.sqlite3').as_uri() + '?mode=ro'
    with sqlite3.connect(database, uri=True) as store:
        paired = store.execute('SELECT 1 FROM pairings WHERE terminal=?', (terminal,)).fetchone()
    if paired:
        tool = Path(__file__).resolve().parents[1] / 'scripts/gateway_identity.py'

        def revoke(peer):
            command = [sys.executable, str(tool), '--directory', str(identity), 'revoke', '--terminal', peer]
            subprocess.run(command, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

        observer = 'fixture-observer-' + uuid.uuid4().hex[:12]
        client = Client(port, (root / 'fingerprint').read_text().strip())
        token = fixture_session(identity, client, observer, 'observer')['access_token']
        try:
            deadline = time.monotonic() + 5.
            while True:
                state = client.request('GET', '/state', 200, token=token)
                if not state['active_task'] and state['control']['holder_terminal_id'] != terminal:
                    break
                if time.monotonic() >= deadline:
                    raise RuntimeError('Existing isolated session still controls the vehicle')
                time.sleep(.15)
        finally:
            revoke(observer)
        revoke(terminal)
    return fixture_code(identity, terminal, port, host)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', required=True, type=Path)
    parser.add_argument('--terminal', required=True)
    parser.add_argument('--host', required=True)
    parser.add_argument('--port', required=True, type=int)
    parser.add_argument('--op', required=True, choices=('pair', 'allow', 'estop-on', 'estop-off',
                        'block-on', 'block-off', 'drive-on', 'drive-off', 'path-on', 'path-off'))
    args = parser.parse_args()
    root = args.root.resolve()
    if not re.fullmatch(r'/tmp/zkxs-p0p1-serve-[a-z0-9-]+/(a|b|c)', str(root)):
        parser.error('Unexpected fixture root')
    if not re.fullmatch(r'windows-[a-z0-9-]{8,56}', args.terminal):
        parser.error('Unexpected test terminal')
    if args.port not in (18470, 18471, 18472) or not (root / 'identity/private-key.pem').is_file():
        parser.error('The isolated fixture is not running')
    if args.op == 'pair':
        payload = renew_isolated_code(root, args.terminal, args.port, args.host)
    elif args.op == 'allow':
        with fixture_database(root / 'identity') as store:
            row = store.execute("UPDATE pairings SET role='operator' WHERE terminal=? AND code_pair=1",
                                (args.terminal,))
            if row.rowcount != 1:
                parser.error('Complete the OPAQUE pairing first')
        payload = {'fixture': root.name, 'operation': args.op}
    else:
        if root.name == 'c':
            parser.error('C provides the archive interface only')
        files = {'estop': 'fixture-estop', 'block': 'fixture-block', 'drive': 'fixture-drive-off',
                 'path': 'fixture-path-block'}
        name, setting = args.op.split('-')
        flag = root / files[name]
        if (setting == 'on') != (name == 'drive'):
            if name == 'path':
                (root / 'fixture-path-clear').unlink(missing_ok=True)
            flag.touch(mode=0o600)
        else:
            flag.unlink(missing_ok=True)
        if args.op == 'path-off':
            deadline = time.monotonic() + 5.
            while not (root / 'fixture-path-clear').exists():
                if time.monotonic() >= deadline:
                    raise RuntimeError('Isolated local costmap clear did not complete')
                time.sleep(.1)
        payload = {'fixture': root.name, 'operation': args.op}
    print(json.dumps(payload, separators=(',', ':')), flush=True)


if __name__ == '__main__':
    main()
