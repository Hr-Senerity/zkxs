"""Provision and administer one private gateway identity on its Jetson host."""

import argparse
import contextlib
import fcntl
import os
from pathlib import Path
import pwd
import re
import secrets
import shutil
import sqlite3
import stat
import subprocess
import tempfile


ALPHABET = '23456789ABCDEFGHJKLMNPQRSTUVWXYZ'
CODE_KEY = 'pair_code_v1'
GENERATION_KEY = 'pair_generation_v1'
CODE_FILE = '配对码.txt'
TLS_FILES = ('certificate.pem', 'private-key.pem')


def identifier(value):
    if value in {'.', '..'} or not re.fullmatch(r'[A-Za-z0-9_.-]{1,64}', value):
        raise argparse.ArgumentTypeError('Invalid vehicle or terminal ID')
    return value


def private(path, *, directory=False):
    info = path.lstat()
    matches = stat.S_ISDIR if directory else stat.S_ISREG
    if not matches(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
        raise ValueError(f'Expected owner-only storage at {path}')


def normalized(value):
    code = re.sub('[ -]', '', value.strip()).upper()
    if len(code) != 12 or any(character not in ALPHABET for character in code):
        raise ValueError('The preset code must have 12 supported letters or digits')
    return code


def generated(previous=''):
    while True:
        code = ''.join(secrets.choice(ALPHABET) for _ in range(12))
        if code != previous:
            return code


def grouped(code):
    return '-'.join(code[index:index + 4] for index in range(0, 12, 4))


def sync_directory(directory):
    descriptor = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def atomic_file(path, content):
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as out:
        temporary = Path(out.name)
        try:
            out.write(content)
            out.flush()
            os.fsync(out.fileno())
            os.replace(temporary, path)
            sync_directory(path.parent)
        finally:
            temporary.unlink(missing_ok=True)


def provision_identity(directory, legacy, vehicle):
    database = directory / 'gateway.sqlite3'
    if legacy and legacy != directory and not database.exists():
        private(legacy, directory=True)
        for name in (*TLS_FILES, 'gateway.sqlite3'):
            private(legacy / name)
        descriptor = os.open(legacy / 'gateway.lock', os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
        with os.fdopen(descriptor, 'rb') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as error:
                raise ValueError('Legacy gateway is active. Stop it before migrating its identity.') from error
            with contextlib.closing(sqlite3.connect(
                (legacy / 'gateway.sqlite3').as_uri() + '?mode=ro', uri=True
            )) as source:
                owner = source.execute("SELECT value FROM config WHERE key='vehicle_id'").fetchone()
                if owner != (vehicle,):
                    raise ValueError('Configured vehicle ID differs from the legacy identity')
                for name in TLS_FILES:
                    target = directory / name
                    data = (legacy / name).read_bytes()
                    if target.exists() and target.read_bytes() != data:
                        raise ValueError('Destination certificate or key differs from legacy identity')
                    if not target.exists():
                        atomic_file(target, data)
                with tempfile.TemporaryDirectory(dir=directory) as temporary:
                    backup = Path(temporary) / database.name
                    with contextlib.closing(sqlite3.connect(backup)) as destination:
                        source.backup(destination)
                    with backup.open('rb') as file:
                        os.fsync(file.fileno())
                    os.replace(backup, database)
                    sync_directory(directory)

    if any((directory / name).exists() for name in TLS_FILES):
        for name in TLS_FILES:
            private(directory / name)
    elif database.exists():
        raise ValueError('Existing authorization database has no certificate and key')
    else:
        with tempfile.TemporaryDirectory(dir=directory) as temporary:
            key, certificate = Path(temporary) / TLS_FILES[1], Path(temporary) / TLS_FILES[0]
            subprocess.run(
                ['openssl', 'req', '-x509', '-nodes', '-newkey', 'ec', '-pkeyopt',
                 'ec_paramgen_curve:P-256', '-days', '3650', '-subj', f'/CN={vehicle}',
                 '-keyout', str(key), '-out', str(certificate)],
                check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            )
            for name in TLS_FILES:
                atomic_file(directory / name, (Path(temporary) / name).read_bytes())


def identity_database(path):
    if path.exists():
        private(path)
    database = sqlite3.connect(path, timeout=5)
    database.execute('PRAGMA foreign_keys=ON')
    return database


def config(database, key):
    row = database.execute('SELECT value FROM config WHERE key=?', (key,)).fetchone()
    return row[0] if row else None


def write_code(database, code):
    database.executemany(
        'INSERT INTO config VALUES(?,?) ON CONFLICT(key) DO UPDATE SET value=excluded.value',
        [(CODE_KEY, code), (GENERATION_KEY, secrets.token_hex(16))],
    )


def publish_code(directory, code):
    atomic_file(directory / CODE_FILE, (grouped(code) + '\n').encode('ascii'))


def init(directory, args):
    provision_identity(directory, args.legacy_dir, args.vehicle)
    with contextlib.closing(identity_database(directory / 'gateway.sqlite3')) as database, database:
        database.execute('BEGIN IMMEDIATE')
        database.execute('CREATE TABLE IF NOT EXISTS config (key TEXT PRIMARY KEY, value TEXT NOT NULL)')
        current = config(database, 'vehicle_id')
        if current and current != args.vehicle:
            raise ValueError('Configured vehicle ID differs from the existing identity')
        database.execute('INSERT OR IGNORE INTO config VALUES(?,?)', ('vehicle_id', args.vehicle))
        selected = config(database, CODE_KEY)
        if selected is None:
            old = directory / CODE_FILE
            preset = args.preset or directory / '预设配对码.txt'
            source = old if old.exists() else preset
            if source.exists() or args.preset:
                private(source)
                selected = normalized(source.read_text(encoding='ascii'))
            else:
                selected = generated()
            write_code(database, selected)
        else:
            selected = normalized(selected)
    publish_code(directory, selected)


def administer(directory, vehicle, action, terminal=None):
    path = directory / 'gateway.sqlite3'
    private(path)
    with contextlib.closing(identity_database(path)) as database, database:
        if action not in {'list', 'show'}:
            database.execute('BEGIN IMMEDIATE')
        if config(database, 'vehicle_id') != vehicle or config(database, CODE_KEY) is None:
            raise ValueError('Vehicle identity is not provisioned for code pairing')
        if action == 'list':
            table = database.execute(
                "SELECT 1 FROM sqlite_master WHERE type='table' AND name='pairings'"
            ).fetchone()
            if table:
                return '\n'.join(
                    f'{terminal}\t{role}' for terminal, role in
                    database.execute('SELECT terminal,role FROM pairings ORDER BY terminal')
                )
            return ''
        elif action == 'show':
            return grouped(config(database, CODE_KEY))
        elif action in {'allow', 'observe'}:
            role = 'operator' if action == 'allow' else 'observer'
            row = database.execute('UPDATE pairings SET role=? WHERE terminal=?', (role, terminal))
            if row.rowcount != 1:
                raise ValueError('No paired terminal with that ID')
        else:
            if action == 'lost':
                if not database.execute('SELECT 1 FROM pairings WHERE terminal=?', (terminal,)).fetchone():
                    raise ValueError('No paired terminal with that ID')
                database.execute('DELETE FROM pairings WHERE terminal=?', (terminal,))
            selected = generated(config(database, CODE_KEY))
            write_code(database, selected)
    if action in {'lost', 'rotate'}:
        publish_code(directory, selected)


def desktop_action(directory, vehicle, lock, action, terminal=None):
    fcntl.flock(lock, fcntl.LOCK_EX)
    try:
        return administer(directory, vehicle, action, terminal)
    except OSError as error:
        # Treat identity storage errors separately from terminal or GUI failures.
        raise ValueError(str(error)) from error
    finally:
        fcntl.flock(lock, fcntl.LOCK_UN)


def desktop(directory, vehicle, lock):
    actions = {'1': 'show', '2': 'list', '3': 'allow', '4': 'rotate', '5': 'lost'}
    while True:
        try:
            print('1 显示配对码\n2 列出终端\n3 允许此终端操控\n4 刷新配对码\n5 终端丢失\n0 退出')
            choice = input('操作编号和回车 ').strip()
            if choice == '0':
                return
            if choice not in actions:
                continue
            action = actions[choice]
            terminal = None
            if action in {'allow', 'lost'}:
                if not desktop_action(directory, vehicle, lock, 'list'):
                    print('尚无已配对终端。')
                    continue
                value = input('终端 ID（回车返回） ').strip()
                if not value:
                    continue
                terminal = identifier(value)
            if action in {'rotate', 'lost'} and input('输入 YES 确认 ').strip() != 'YES':
                continue
            result = desktop_action(directory, vehicle, lock, action, terminal)
            print(result or ('尚无已配对终端。' if action == 'list' else '操作完成。'))
        except EOFError:
            return
        except (argparse.ArgumentTypeError, ValueError, sqlite3.DatabaseError) as error:
            print(f'操作失败：{error}')


def desktop_gui(directory, vehicle, lock):
    title = f'车辆连接管理 {vehicle}'

    def dialog(*options):
        answer = subprocess.run(
            ['zenity', '--title', title, *options], check=False, text=True, stdout=subprocess.PIPE,
        )
        if answer.returncode in (1, 5):
            return None
        if answer.returncode:
            # Do not include dialog arguments (possibly the pairing code) in errors.
            raise subprocess.CalledProcessError(answer.returncode, 'zenity')
        return answer.stdout.rstrip('\n')

    def operate(action):
        terminal = None
        if action in {'allow', 'lost'}:
            terminals = desktop_action(directory, vehicle, lock, 'list')
            if not terminals:
                dialog('--info', '--text=尚无已配对终端。')
                return
            rows = [field for row in terminals.splitlines() for field in row.split('\t')]
            terminal = dialog(
                '--list', '--width=540', '--height=320', '--text=选择已配对终端',
                '--column=终端 ID', '--column=权限', '--print-column=1',
                '--ok-label=继续', '--cancel-label=取消', *rows,
            )
            if not terminal:
                return
            if terminal not in rows[::2]:
                raise ValueError('Invalid terminal selection')
        if action in {'rotate', 'lost'}:
            prompt = ('刷新配对码后，已登记终端保持连接。'
                      if action == 'rotate' else f'撤销终端 {terminal} 并刷新配对码？')
            if dialog('--question', f'--text={prompt}', '--ok-label=确认', '--cancel-label=取消') is None:
                return
        result = desktop_action(directory, vehicle, lock, action, terminal)
        message = result or ('尚无已配对终端。' if action == 'list' else '操作完成。')
        dialog('--info', '--no-markup', f'--text={message}', '--ok-label=关闭')

    while True:
        action = dialog(
            '--list', '--width=460', '--height=330', '--text=选择连接管理操作',
            '--column=ID', '--hide-column=1',
            '--column=操作', '--print-column=1', '--ok-label=继续', '--cancel-label=关闭',
            'show', '显示配对码', 'list', '列出终端', 'allow', '允许此终端操控',
            'rotate', '刷新配对码', 'lost', '终端丢失',
        )
        if action is None:
            return
        if not action:
            continue
        if action not in {'show', 'list', 'allow', 'rotate', 'lost'}:
            raise ValueError('Unexpected connection menu selection')
        try:
            operate(action)
        except (ValueError, sqlite3.DatabaseError) as error:
            dialog('--error', '--no-markup', f'--text={error}')


def desktop_exec_arg(value):
    value = str(value).replace('%', '%%')
    if re.fullmatch(r'[A-Za-z0-9_./-]+', value):
        return value
    quoted = re.sub(r'([\\`"$])', r'\\\1', value)
    return '"' + quoted.replace('\\', '\\\\') + '"'


def install_desktop(account, args):
    data_home = Path(os.environ.get('XDG_DATA_HOME') or Path(account.pw_dir) / '.local/share')
    menu = data_home / 'applications'
    menu.mkdir(parents=True, exist_ok=True)
    gui = shutil.which('zenity') is not None
    command = ['/bin/bash', Path(__file__).resolve().with_name('connect.sh'),
               '--user', args.user, '--vehicle', args.vehicle]
    if args.directory:
        command.extend(('--directory', args.directory))
    command.append('desktop-gui' if gui else 'desktop')
    entry = (
        f'[Desktop Entry]\nType=Application\nName=车辆连接管理 {args.vehicle}\n'
        f'Terminal={str(not gui).lower()}\nCategories=Utility;\n'
        'Exec=' + ' '.join(desktop_exec_arg(part) for part in command) + '\n'
    )
    atomic_file(menu / f'aether-connect-{args.vehicle}.desktop', entry.encode())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--user', required=True)
    parser.add_argument('--vehicle', type=identifier, required=True)
    parser.add_argument('--directory', type=Path, help='Explicit private identity for an isolated instance')
    parser.add_argument('--legacy-dir', type=Path)
    parser.add_argument('--preset', type=Path)
    commands = parser.add_subparsers(dest='action', required=True)
    for name in ('init', 'list', 'show', 'rotate', 'desktop', 'desktop-gui', 'install-desktop'):
        commands.add_parser(name)
    for name in ('allow', 'observe', 'lost'):
        commands.add_parser(name).add_argument('terminal', type=identifier)
    args = parser.parse_args()
    os.umask(0o077)
    account = pwd.getpwnam(args.user)
    if account.pw_uid != os.getuid() or os.getuid() == 0:
        parser.error('Run as the configured non-root deployment user')
    try:
        if args.directory:
            directory = args.directory
        else:
            parent = Path(account.pw_dir) / 'connect'
            parent.mkdir(mode=0o700, exist_ok=True)
            private(parent, directory=True)
            directory = parent / args.vehicle
        if not directory.is_absolute():
            raise ValueError('Identity directory must be absolute')
        if args.action == 'init':
            directory.mkdir(mode=0o700, exist_ok=True)
        private(directory, directory=True)
        if args.action == 'install-desktop':
            install_desktop(account, args)
            return
        descriptor = os.open(directory / '.connect.lock', os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW, 0o600)
        with os.fdopen(descriptor, 'rb') as lock:
            if args.action == 'desktop':
                desktop(directory, args.vehicle, lock)
            elif args.action == 'desktop-gui':
                desktop_gui(directory, args.vehicle, lock)
            else:
                fcntl.flock(lock, fcntl.LOCK_EX)
                if args.action == 'init':
                    init(directory, args)
                else:
                    result = administer(directory, args.vehicle, args.action, getattr(args, 'terminal', None))
                    if result:
                        print(result)
    except (OSError, ValueError, sqlite3.DatabaseError, subprocess.CalledProcessError) as error:
        parser.exit(1, f'Connect: {error}\n')


if __name__ == '__main__':
    main()
