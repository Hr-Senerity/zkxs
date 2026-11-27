"""Local operator CLI for the dedicated P1-7 fixture. Run inside the core container."""

import argparse
import json
import re
import socket
import sqlite3
from pathlib import Path
import uuid

ROOT = Path('/tmp/zkxs-track-p1-7')
STATUS_ROOT = Path('/tmp/zkxs-p1-status-win')
COMPLETE_ROOT = Path('/tmp/zkxs-p0p1-serve-p111/a')
ADDRESS = '192.168.1.4'
PORT = 18483
STATUS_PORT = 18486
COMPLETE_PORT = 18470


def request(payload, root):
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
        client.settimeout(8)
        client.connect(str(root / 'control.sock'))
        with client.makefile('rwb') as stream:
            stream.write(json.dumps(payload).encode() + b'\n')
            stream.flush()
            reply = json.loads(stream.readline())
    if 'error' in reply:
        raise SystemExit(reply['error'])
    return reply


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    profile = parser.add_mutually_exclusive_group()
    profile.add_argument('--program-status', action='store_true')
    profile.add_argument('--complete', action='store_true')
    commands = parser.add_subparsers(dest='command', required=True)
    settings = commands.add_parser('set')
    for name in ('remote', 'body', 'state'):
        settings.add_argument('--' + name, choices=('on', 'off'))
    for name in ('near', 'path', 'media'):
        settings.add_argument('--' + name, choices=('on', 'off'))
    settings.add_argument('--mode', choices=('auto', 'manual', 'unknown'))
    settings.add_argument('--chassis', choices=('online', 'fault', 'unknown'))
    settings.add_argument('--pulse-ms', type=int)
    status = commands.add_parser('status')
    status.add_argument('--chassis', choices=('online', 'fault', 'unknown'))
    status.add_argument('--mode', choices=('auto', 'manual', 'unknown'))
    status.add_argument('--localization', choices=('slam', 'mapless', 'unknown', 'stale'))
    goal = commands.add_parser('goal')
    goal.add_argument('uuid', type=lambda value: uuid.UUID(value).hex)
    operation = goal.add_mutually_exclusive_group(required=True)
    operation.add_argument('--abort', action='store_true')
    operation.add_argument('--remaining', type=int)
    commands.add_parser('snapshot')
    receipt = commands.add_parser('receipt')
    receipt.add_argument('uuid', type=lambda value: str(uuid.UUID(value)))
    ticket = commands.add_parser('pair')
    ticket.add_argument('role', choices=('operator', 'observer'))
    ticket.add_argument('terminal')
    grant = commands.add_parser('allow')
    grant.add_argument('terminal')
    args = parser.parse_args()
    root, port = ((COMPLETE_ROOT, COMPLETE_PORT) if args.complete else
                  (STATUS_ROOT, STATUS_PORT) if args.program_status else (ROOT, PORT))

    if args.command == 'pair':
        if not re.fullmatch(r'windows-[a-z0-9-]{8,56}', args.terminal):
            parser.error('Expected a dedicated Windows terminal ID')
        request({'command': 'snapshot'}, root)
        from live_gateway import fixture_code
        value = fixture_code(root / 'identity', args.terminal, port, ADDRESS)
        path = root / (args.role + '-ticket.json')
        temporary = path.with_suffix('.tmp')
        with temporary.open('x') as stream:
            temporary.chmod(0o600)
            json.dump(value, stream)
        temporary.replace(path)
        print(path)
        return

    if args.command == 'allow':
        if not re.fullmatch(r'windows-[a-z0-9-]{8,56}', args.terminal):
            parser.error('Expected a dedicated Windows terminal ID')
        request({'command': 'snapshot'}, root)
        from live_gateway import fixture_database
        with fixture_database(root / 'identity') as store:
            updated = store.execute("UPDATE pairings SET role='operator' WHERE terminal=? AND code_pair=1",
                                    (args.terminal,))
            if updated.rowcount != 1:
                parser.error('Complete the OPAQUE pairing first')
        return

    if args.command == 'receipt':
        request({'command': 'snapshot'}, root)
        database = (root / 'identity/gateway.sqlite3').as_uri() + '?mode=ro'
        with sqlite3.connect(database, uri=True) as connection:
            rows = connection.execute(
                'SELECT p.role, r.status, r.response FROM requests r '
                'JOIN pairings p ON p.principal=r.principal WHERE r.id=?', (args.uuid,))
            print(json.dumps([{'role': role, 'http': status, 'body': json.loads(body)}
                              for role, status, body in rows if body]))
        return

    print(json.dumps(request(vars(args), root), separators=(',', ':')))


if __name__ == '__main__':
    main()
