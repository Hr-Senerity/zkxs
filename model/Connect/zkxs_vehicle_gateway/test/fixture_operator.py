"""Provide narrow, local-only fixture operations over the owner-controlled SSH link."""

import argparse
import json
from pathlib import Path
import re

from live_gateway import provision


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', required=True, type=Path)
    parser.add_argument('--terminal', required=True)
    parser.add_argument('--host', required=True)
    parser.add_argument('--port', required=True, type=int)
    parser.add_argument('--op', required=True, choices=('pair', 'estop-on', 'estop-off',
                        'block-on', 'block-off', 'drive-on', 'drive-off'))
    args = parser.parse_args()
    root = args.root.resolve()
    if not re.fullmatch(r'/tmp/zkxs-p0p1-serve-[a-z0-9-]+/(a|b|c)', str(root)):
        parser.error('Unexpected fixture root')
    if not re.fullmatch(r'windows-[a-z0-9-]{8,56}', args.terminal):
        parser.error('Unexpected test terminal')
    if args.port not in (18470, 18471, 18472) or not (root / 'identity/private-key.pem').is_file():
        parser.error('The isolated fixture is not running')
    if args.op == 'pair':
        payload = provision(root / 'identity', args.terminal, 'operator', args.port, True, args.host)
    else:
        if root.name == 'c':
            parser.error('C provides the archive interface only')
        files = {'estop': 'fixture-estop', 'block': 'fixture-block', 'drive': 'fixture-drive-off'}
        name, setting = args.op.split('-')
        flag = root / files[name]
        if (setting == 'on') != (name == 'drive'):
            flag.touch(mode=0o600)
        else:
            flag.unlink(missing_ok=True)
        payload = {'fixture': root.name, 'operation': args.op}
    print(json.dumps(payload, separators=(',', ':')), flush=True)


if __name__ == '__main__':
    main()
