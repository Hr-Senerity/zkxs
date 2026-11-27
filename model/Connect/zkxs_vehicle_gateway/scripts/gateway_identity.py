#!/usr/bin/env python3
"""Local terminal revocation for a running V1 vehicle gateway."""

import argparse
import os
from pathlib import Path
import re
import sqlite3
import stat


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory', type=Path, required=True)
    command = parser.add_subparsers(dest='command', required=True)
    revoke = command.add_parser('revoke')
    revoke.add_argument('--terminal', required=True)
    args = parser.parse_args()
    if not re.fullmatch(r'[a-zA-Z0-9_.-]{1,64}', args.terminal):
        parser.error('Invalid terminal ID')
    info = args.directory.lstat()
    if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.geteuid() or info.st_mode & 0o077:
        parser.error('Identity directory must be owner-only')
    database = args.directory / 'gateway.sqlite3'
    with sqlite3.connect(database.as_uri() + '?mode=rw', uri=True, timeout=2) as conn:
        conn.execute('PRAGMA foreign_keys=ON')
        conn.execute('BEGIN IMMEDIATE')
        conn.execute('DELETE FROM pairings WHERE terminal=?', (args.terminal,))


if __name__ == '__main__':
    main()
