#!/usr/bin/env python3
"""Local pairing and revocation for a running V1 vehicle gateway."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import secrets
import sqlite3
import ssl
import stat
import sys
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory', type=Path, required=True)
    command = parser.add_subparsers(dest='command', required=True)
    pair = command.add_parser('pair')
    pair.add_argument('--terminal', required=True)
    pair.add_argument('--address', required=True, help='HTTPS origin of the vehicle')
    pair.add_argument('--role', choices=('observer', 'operator'), default='observer')
    pair.add_argument('--allow-estop-reset', action='store_true',
                      help='Explicitly grant an operator permission to reset a released emergency stop')
    revoke = command.add_parser('revoke')
    revoke.add_argument('--terminal', required=True)
    args = parser.parse_args()
    if args.command == 'pair' and args.allow_estop_reset and args.role != 'operator':
        parser.error('Emergency stop reset requires the operator role')
    if not re.fullmatch(r'[a-zA-Z0-9_.-]{1,64}', args.terminal):
        parser.error('Invalid terminal ID')
    info = args.directory.lstat()
    if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.geteuid() or info.st_mode & 0o077:
        parser.error('Identity directory must be owner-only')
    database = args.directory / 'gateway.sqlite3'
    with sqlite3.connect(database.as_uri() + '?mode=rw', uri=True, timeout=2) as conn:
        conn.execute('PRAGMA foreign_keys=ON')
        conn.execute('BEGIN IMMEDIATE')
        vehicle = conn.execute("SELECT value FROM config WHERE key='vehicle_id'").fetchone()[0]
        if args.command == 'revoke':
            conn.execute('DELETE FROM tickets WHERE terminal=?', (args.terminal,))
            conn.execute('DELETE FROM pairings WHERE terminal=?', (args.terminal,))
            return
        if not re.fullmatch(r'https://[^/\s@?#]+(?::[0-9]+)?', args.address):
            parser.error('Use an HTTPS origin')
        if not sys.stdout.isatty():
            parser.error('Pairing credential must be displayed at the local terminal')
        if conn.execute('SELECT 1 FROM pairings WHERE terminal=?', (args.terminal,)).fetchone():
            parser.error('Terminal is already paired. Revoke locally before replacing it.')
        leaf = (args.directory / 'certificate.pem').read_text().split('-----END CERTIFICATE-----')[0]
        fingerprint = hashlib.sha256(
            ssl.PEM_cert_to_DER_cert(leaf + '-----END CERTIFICATE-----')).hexdigest()
        code = secrets.token_hex(24)
        now = int(time.time())
        conn.execute('DELETE FROM tickets WHERE expires<=? OR terminal=?', (now, args.terminal))
        if conn.execute('SELECT count(*) FROM tickets').fetchone()[0] >= 64:
            parser.error('Pairing ticket quota reached')
        conn.execute('INSERT INTO tickets (digest,terminal,role,expires,estop_reset) VALUES (?,?,?,?,?)', (
            hashlib.sha256(code.encode()).hexdigest(), args.terminal, args.role, now + 120,
            int(args.allow_estop_reset)))
        display = {'vehicle_id': vehicle, 'address': args.address, 'terminal_id': args.terminal,
                   'tls_fingerprint': fingerprint, 'pairing_code': code, 'expires_in_s': 120}
    print(json.dumps(display))


if __name__ == '__main__':
    main()
