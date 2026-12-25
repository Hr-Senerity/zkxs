"""A/B protocol test with real TLS, native OPAQUE and a migrated gateway database."""

import argparse
import contextlib
import hashlib
import os
from pathlib import Path
import pwd
import secrets
import signal
import socket
import sqlite3
import ssl
import subprocess
import time
import uuid

from client import Client, EventStream


def observed_pin(port):
    with socket.create_connection(('127.0.0.1', port), timeout=1) as stream:
        with ssl._create_unverified_context().wrap_socket(stream) as tls:
            return hashlib.sha256(tls.getpeercert(binary_form=True)).hexdigest()


@contextlib.contextmanager
def gateway(args, directory, vehicle, port, domain, *, legacy=False):
    executable = args.legacy if legacy else args.gateway
    fleet = [] if not vehicle.endswith('-b') else [
        '-p', 'fleet_session_id:=code-test-fleet',
        '-p', 'fleet_view_publisher:=relay-writer',
        '-p', 'fleet_view_readers:=[panel-b]',
    ]
    with (args.root / f'{directory.name}-{uuid.uuid4().hex[:8]}.log').open('w') as out:
        process = subprocess.Popen(
            [str(executable), '--ros-args', '-p', f'vehicle_id:={vehicle}',
             '-p', f'identity_directory:={directory}', '-p', f'port:={port}', *fleet],
            stdout=out, stderr=subprocess.STDOUT, start_new_session=True,
            env=dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST'),
        )
        try:
            for _ in range(75):
                assert process.poll() is None, (vehicle, process.returncode)
                try:
                    pin = observed_pin(port)
                    break
                except OSError:
                    time.sleep(.15)
            else:
                raise RuntimeError('Gateway TLS listener did not become ready')
            yield Client(port, pin)
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                process.wait(timeout=10)


def admin(args, directory, vehicle, *words, options=()):
    subprocess.run(
        ['bash', str(args.connect), '--user', pwd.getpwuid(os.getuid()).pw_name,
         '--directory', str(directory), '--vehicle', vehicle, *map(str, options), *words],
        check=True,
    )


def code(directory):
    return (directory / '配对码.txt').read_text().strip().replace('-', '')


def exchange(args, client, vehicle, terminal, password, *, wrong_pin=False):
    with subprocess.Popen(
        [str(args.client)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
        text=True,
    ) as worker:
        worker.stdin.write(password + '\n')
        worker.stdin.flush()
        data = {'vehicle_id': vehicle, 'terminal_id': terminal, 'scheme': 'opaque-v1'}
        response = client.request('POST', '/pair/start', 200, data | {'ke1': worker.stdout.readline().strip()})
        assert response['vehicle_id'] == vehicle and response['tls_fingerprint'] == client.fingerprint
        pin = '00' * 32 if wrong_pin else client.fingerprint
        worker.stdin.write('\n'.join([vehicle, terminal, pin, response['ke2'], '']))
        worker.stdin.flush()
        ke3 = worker.stdout.readline().strip()
        ok = worker.wait(timeout=8) == 0
        if not ok:
            return None
        return data | {'exchange_id': response['exchange_id'], 'ke3': ke3}


def pair(args, client, vehicle, terminal, password):
    pending = exchange(args, client, vehicle, terminal, password)
    assert pending
    session = client.request('POST', '/pair/finish', 200, pending)
    assert session['role'] == 'observer' and 'task:write' not in session['permissions']
    duplicate = client.request('POST', '/pair/finish', 401, pending)
    assert duplicate['error']['code'] == 'UNAUTHORIZED'
    return session


def refresh(client, vehicle, session, status=200):
    return client.request('POST', '/session/refresh', status,
                          {'vehicle_id': vehicle, 'refresh_token': session['refresh_token']})


def acquire(client, vehicle, session, status):
    token = session['access_token']
    state = client.request('GET', '/state', 200, token=token)
    return client.request('POST', '/control/leases', status, {
        'vehicle_id': vehicle, 'request_id': str(uuid.uuid4()),
        'expected_revision': state['control']['revision'],
    }, token)


def mirror(args, client, vehicle_a, vehicle_b, reader, directory):
    assert 'fleet:view:read' in reader['permissions']
    writer = pair(args, client, vehicle_b, 'relay-writer', code(directory))
    assert 'fleet:view:publish' not in writer['permissions']
    members = []
    for vehicle in (vehicle_a, vehicle_b):
        binding = {'kind': 'localization_session', 'frame_id': 'map',
                   'localization_session_id': f'{vehicle}-test', 'coordinate_epoch': '1'}
        grid = {'vehicle_id': vehicle, 'binding': binding, 'grid_revision': '1',
                'width_px': 1, 'height_px': 1, 'resolution_m': .1,
                'origin': {'x_m': 0, 'y_m': 0, 'yaw_rad': 0}, 'encoding': 'occupancy_png8',
                'png_base64': 'iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAAAAAA6fptVAAAACklEQVR4nGNgAAAAAgABSK+kcQAAAABJRU5ErkJggg=='}
        members.append({'vehicle_id': vehicle, 'online': True, 'binding': binding, 'pose': None,
                        'grid': grid, 'registration': {'status': 'VALID', 'registration_revision': '1'}})
    snapshot = {'fleet_session_id': 'code-test-fleet', 'leader_epoch': '1', 'revision': '1',
                'view': {'reference_version': '1', 'anchor_vehicle_id': vehicle_a, 'members': members}}
    client.request('PUT', '/fleet/view', 403, snapshot, writer['access_token'])
    admin(args, directory, vehicle_b, 'allow', 'relay-writer')
    writer = refresh(client, vehicle_b, writer)
    assert 'fleet:view:publish' in writer['permissions']
    client.request('PUT', '/fleet/view', 200, snapshot, writer['access_token'])
    visible = client.request('GET', '/fleet/view', 200, token=reader['access_token'])
    assert [member['grid']['vehicle_id'] for member in visible['view']['members']] == [vehicle_a, vehicle_b]
    anchor_grid = members[0]['grid']
    anchor_ref = {key: anchor_grid[key] for key in ('vehicle_id', 'binding', 'grid_revision')}
    snapshot['revision'] = '2'
    snapshot['view'].update(members=members[1:], reference_grid_ref=anchor_ref)
    client.request('PUT', '/fleet/view', 200, snapshot, writer['access_token'])
    visible = client.request('GET', '/fleet/view?layers=refs', 200, token=reader['access_token'])
    assert visible['view']['reference_grid_ref'] == anchor_ref
    assert [member['vehicle_id'] for member in visible['view']['members']] == [vehicle_b]
    client.request('GET', f'/fleet/grids/{vehicle_a}?revision=1', 404, token=reader['access_token'])
    assert client.request('GET', '/fleet/reference/grid?revision=1', 200,
                          token=reader['access_token']) == anchor_grid
    client.request('GET', '/fleet/reference/grid?revision=2', 404, token=reader['access_token'])
    print('PASS a B-only observer reads both relayed grid layers without A credentials', flush=True)
    print('PASS removed anchor hidden as member, preserved as a distinct authorized reference layer', flush=True)


def main(args):
    os.umask(0o077)
    args.root.mkdir(mode=0o700)
    legacy, a, b = (args.root / name for name in ('legacy', 'a', 'b'))
    vehicle_a, vehicle_b = 'aether-code-test-a', 'aether-code-test-b'
    admin(args, legacy, vehicle_a, 'init')
    with gateway(args, legacy, vehicle_a, 18472, 217, legacy=True) as old:
        def legacy_ticket(terminal):
            token = secrets.token_hex(24)
            with contextlib.closing(sqlite3.connect(legacy / 'gateway.sqlite3')) as database, database:
                database.execute(
                    'INSERT INTO tickets (digest,terminal,role,expires) VALUES (?,?,?,?)',
                    (hashlib.sha256(token.encode()).hexdigest(), terminal, 'operator', int(time.time() + 300)),
                )
            return dict(vehicle_id=vehicle_a, terminal_id=terminal, pairing_code=token)

        existing = old.request('POST', '/pair', 200, legacy_ticket('existing-a'))
        outstanding = legacy_ticket('unused-a')
        old_pin = old.fingerprint
    with contextlib.closing(sqlite3.connect(legacy / 'gateway.sqlite3')) as database, database:
        database.execute("DELETE FROM config WHERE key IN ('pair_code_v1','pair_generation_v1')")
    (legacy / '配对码.txt').unlink()
    admin(args, a, vehicle_a, 'init', options=('--legacy-dir', legacy))
    preset = args.root / 'b-preset.txt'
    preset.write_text(''.join(secrets.choice('23456789ABCDEFGHJKLMNPQRSTUVWXYZ') for _ in range(12)))
    admin(args, b, vehicle_b, 'init', options=('--preset', preset))
    assert code(b) == preset.read_text()
    preset.unlink()
    a_code, b_code = code(a), code(b)
    assert a_code != b_code

    with gateway(args, a, vehicle_a, 18472, 217) as car_a, gateway(args, b, vehicle_b, 18473, 218) as car_b:
        assert car_a.fingerprint == old_pin
        car_a.request('POST', '/pair', 404, outstanding)
        original = refresh(car_a, vehicle_a, existing)
        assert original['role'] == 'operator'
        assert car_b.request('GET', '/pair/info', 200)['vehicle_id'] == vehicle_b
        assert not exchange(args, car_a, vehicle_a, 'cross-b', b_code)
        assert not exchange(args, car_b, vehicle_b, 'cross-a', a_code)
        assert not exchange(args, car_a, vehicle_a, 'wrong-pin', a_code, wrong_pin=True)
        a_panel = pair(args, car_a, vehicle_a, 'panel-a', a_code)
        b_panel = pair(args, car_b, vehicle_b, 'panel-b', b_code)
        car_a.request('GET', '/state', 401, token=b_panel['access_token'])
        mirror(args, car_b, vehicle_a, vehicle_b, b_panel, b)
        assert acquire(car_a, vehicle_a, a_panel, 403)['error']['code'] == 'FORBIDDEN'
        admin(args, a, vehicle_a, 'allow', 'panel-a')
        a_panel = refresh(car_a, vehicle_a, a_panel)
        assert a_panel['role'] == 'operator'
        held = acquire(car_a, vehicle_a, a_panel, 201)
        assert held['lease_id']
        assert acquire(car_a, vehicle_a, original, 409)['error']['code'] == 'LEASE_BUSY'
        print('PASS independent codes, TLS binding, legacy migration, read-only and exclusive lease', flush=True)

        pending = exchange(args, car_a, vehicle_a, 'unfinished-a', a_code)
        admin(args, a, vehicle_a, 'rotate')
        assert code(a) != a_code and code(b) == b_code
        car_a.request('POST', '/pair/finish', 401, pending)
        assert not exchange(args, car_a, vehicle_a, 'old-code-a', a_code)
        survivor = pair(args, car_a, vehicle_a, 'survivor-a', code(a))
        a_panel = refresh(car_a, vehicle_a, a_panel)
        with contextlib.closing(EventStream(car_a, survivor['access_token'], vehicle_a)):
            pass
        token = a_panel['access_token']
        control = car_a.request('GET', '/state', 200, token=token)['control']
        car_a.request('POST', f"/control/leases/{held['lease_id']}/renew", 200, {
            'renew_seq': '1', 'vehicle_id': vehicle_a, 'request_id': str(uuid.uuid4()),
            'expected_revision': control['revision'], 'lease_id': held['lease_id'],
            'lease_epoch': held['lease_epoch'],
        }, token)
        before_lost = code(a)
        admin(args, a, vehicle_a, 'lost', 'panel-a')
        assert code(a) != before_lost and code(b) == b_code
        refresh(car_a, vehicle_a, a_panel, 401)
        car_a.request('GET', '/state', 401, token=a_panel['access_token'])
        successor = acquire(car_a, vehicle_a, original, 201)
        assert successor['lease_id'] != held['lease_id']
        survivor = refresh(car_a, vehicle_a, survivor)
        b_panel = refresh(car_b, vehicle_b, b_panel)
        saved = code(a), code(b), car_a.fingerprint, car_b.fingerprint
        print('PASS ordinary rotation, pending exchange rejection, lost credentials and lease', flush=True)

    for directory, vehicle in ((a, vehicle_a), (b, vehicle_b)):
        admin(args, directory, vehicle, 'init')
    with gateway(args, a, vehicle_a, 18472, 217) as car_a, gateway(args, b, vehicle_b, 18473, 218) as car_b:
        assert saved == (code(a), code(b), car_a.fingerprint, car_b.fingerprint)
        survivor = refresh(car_a, vehicle_a, survivor)
        b_panel = refresh(car_b, vehicle_b, b_panel)
        assert survivor['terminal_id'] == 'survivor-a' and b_panel['terminal_id'] == 'panel-b'
        print('PASS repeated deployment and fresh gateway processes preserve codes, certs and sessions', flush=True)


if __name__ == '__main__':
    parse = argparse.ArgumentParser(description=__doc__)
    for option in ('root', 'client', 'connect', 'gateway', 'legacy'):
        parse.add_argument('--' + option, type=Path, required=True)
    main(parse.parse_args())
