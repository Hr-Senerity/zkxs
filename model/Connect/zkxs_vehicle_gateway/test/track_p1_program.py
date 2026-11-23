"""Check P1 program commands and the status vectors through the real V1 gateway."""

import sqlite3
import uuid

from client import EventStream
from live_gateway import eventually, provision


def exercise_program(client, root, args, fixture):
    path = '/programs/action'

    def pair(role):
        ticket = provision(root / 'identity', 'p1-program-' + role, role, args.port)
        reply = client.request('POST', '/pair', 200, {
            key: ticket[key] for key in ('vehicle_id', 'terminal_id', 'pairing_code')})
        assert ('program:write' in reply['permissions']) == (role == 'operator')
        return reply['access_token']

    operator, observer = pair('operator'), pair('observer')

    def state():
        return client.request('GET', '/state', 200, token=observer)

    def when(test):
        return eventually(lambda: value if test(value := state()) else None)

    def request(revision, **fields):
        return dict(vehicle_id=args.vehicle, request_id=str(uuid.uuid4()),
                    expected_revision=revision, **fields)

    def post(route, status, payload, token=operator):
        return client.request('POST', route, status, payload, token)

    first = when(lambda value: value['capabilities']['program_control'] and
                 value['health']['chassis'] == 'ONLINE' and value['localization']['method'] == 'SLAM')
    assert first['program']['state'] == 'UNKNOWN' and first['program']['job'] is None
    assert first['localization']['confidence'] is None and first['localization']['rtk_mode'] is None
    missing_lease = request(first['program']['revision'], action='start', lease_id='not-held', lease_epoch='1')
    assert post(path, 403, missing_lease, observer)['error']['code'] == 'FORBIDDEN'
    assert post(path, 409, missing_lease)['error']['code'] == 'LEASE_EXPIRED'
    lease = post('/control/leases', 201, request(first['control']['revision']))
    fields = {key: lease[key] for key in ('lease_id', 'lease_epoch')}
    renew = '/control/leases/' + lease['lease_id'] + '/renew'

    backend_status = {'disabled': 'NOT_CONFIGURED', 'success': 'SUCCEEDED', 'failure': 'FAILED'}
    initial_revision = state()['program']['revision']
    for action, target in [('start', 'RUNNING'), ('stop', 'STOPPED')]:
        current = state()
        post(renew, 200, request(current['control']['revision'], **fields))
        body = request(current['program']['revision'], action=action, **fields)
        with EventStream(client, observer, args.vehicle, current['cursor']) as stream:
            ack = post(path, 202, body)
            assert ack['program']['job'] == {
                'request_id': body['request_id'], 'action': action,
                'status': 'ACCEPTED', 'error_code': None
            }

            def finished(event):
                job = event.get('replace', {}).get('program', {}).get('job') or {}
                return job.get('request_id') == body['request_id'] and job['status'] != 'ACCEPTED'

            terminal = stream.until(finished)['replace']['program']
        assert terminal == state()['program']
        assert terminal['job']['status'] == backend_status[args.program_backend]
        if args.program_backend == 'success':
            assert terminal['state'] == target and terminal['job']['error_code'] is None
        elif args.program_backend == 'failure':
            assert terminal['state'] == 'UNKNOWN'
            assert terminal['job']['error_code'] == f'PROGRAM_{action.upper()}_FAILED'
        else:
            assert terminal['state'] == 'UNKNOWN' and terminal['job']['error_code'] == 'PROGRAM_NOT_CONFIGURED'
        assert post(path, 202, body) == ack and state()['program'] == terminal
        assert post(path, 409, dict(body, action='stop' if action == 'start' else 'start'))[
            'error']['code'] == 'ID_CONFLICT'
        assert post(path, 409, request(initial_revision, action=action, **fields))[
            'error']['code'] == 'STALE_REVISION'
        with sqlite3.connect((root / 'identity/gateway.sqlite3').as_uri() + '?mode=ro', uri=True) as database:
            assert database.execute('SELECT count(*) FROM requests WHERE id=? AND status=202',
                                    (body['request_id'],)).fetchone()[0] == 1
        print(f'PASS {args.program_backend} {action}: ACCEPTED then {terminal["job"]["status"]}, '
              f'state={terminal["state"]}, WSS/GET same result and one durable 202', flush=True)
    post('/control/leases/' + lease['lease_id'] + '/release', 200,
         request(state()['control']['revision'], **fields))
    if args.program_backend != 'disabled':
        return

    fixture.operate({'command': 'status', 'chassis': 'fault', 'mode': 'manual', 'localization': 'mapless'})
    when(lambda value: value['health']['chassis'] == 'FAULT' and value['safety']['drive_mode'] == 'MANUAL'
         and value['localization']['method'] == 'MAPLESS')
    fixture.operate({'command': 'status', 'chassis': 'unknown', 'mode': 'unknown', 'localization': 'unknown'})
    ambiguous = when(lambda value: value['health']['chassis'] == 'UNKNOWN' and value['safety']['drive_mode'] is None
                     and value['localization']['method'] is None)
    assert ambiguous['localization']['ready']
    fixture.operate({'command': 'status', 'chassis': 'online', 'mode': 'auto', 'localization': 'slam'})
    when(lambda value: value['health']['chassis'] == 'ONLINE' and value['localization']['method'] == 'SLAM'
         and value['safety']['drive_mode'] == 'AUTO')
    fixture.operate({'command': 'set', 'state': 'off'})
    stale = when(lambda value: not value['safety']['drive_feedback_fresh'])
    assert stale['health']['chassis'] == 'UNKNOWN' and stale['safety']['drive_mode'] is None
    assert stale['safety']['remote_estop_active'] is None and stale['safety']['chassis_estop_active'] is None
    fixture.operate({'command': 'set', 'state': 'on'})
    when(lambda value: value['health']['chassis'] == 'ONLINE')
    fixture.operate({'command': 'status', 'localization': 'stale'})
    stale = when(lambda value: value['localization']['method'] is None)
    assert not stale['localization']['ready']
    assert stale['localization']['rtk_mode'] is None and stale['localization']['confidence'] is None
    print('PASS chassis ONLINE/FAULT/UNKNOWN, board AUTO/MANUAL/unknown, STATE outage and '
          'SLAM/MAPLESS/unknown localization without RTK or confidence fabrication', flush=True)
