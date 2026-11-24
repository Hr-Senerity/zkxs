"""Drive the 2B gateway using real HTTPS/WSS and simulated safety inputs."""
import hashlib
import json
import sqlite3
import time
import uuid

from client import EventStream
from live_gateway import eventually
from zkxs_task_executor.msg import MapBinding


def exercise(client, identity, args, sim, provision):
    vehicle = args.vehicle
    reset_uri = '/safety/estop/reset'

    def pair(terminal, role, reset=False):
        ticket = provision(identity, terminal, role, args.port, reset)
        assert ticket['tls_fingerprint'] == client.fingerprint
        data = {key: ticket[key] for key in ('vehicle_id', 'terminal_id', 'pairing_code')}
        reply = client.request('POST', '/pair', 200, data)
        assert ('estop:reset' in reply['permissions']) == (role == 'operator')
        refreshed = client.request('POST', '/session/refresh', 200, {
            'vehicle_id': vehicle, 'refresh_token': reply['refresh_token']
        })
        assert refreshed['permissions'] == reply['permissions']
        return refreshed['access_token']

    observer = pair('read-only-2b', 'observer')
    operator = pair('operator-2b', 'operator')
    other_operator = pair('legacy-operator-2b', 'operator', True)

    def state():
        return client.request('GET', '/state', 200, token=observer)

    def write(revision, **fields):
        return {'vehicle_id': vehicle, 'request_id': str(uuid.uuid4()),
                'expected_revision': revision, **fields}

    def acquire(token):
        return client.request('POST', '/control/leases', 201,
                              write(state()['control']['revision']), token)

    def fields_for(lease):
        return {key: lease[key] for key in ('lease_id', 'lease_epoch')}

    def lease_write(lease, token, method):
        return client.request('POST', '/control/leases/' + lease['lease_id'] + '/' + method,
            200, write(state()['control']['revision'], **fields_for(lease)), token)

    def code(path, expected_status, body, token, expected_code):
        got = client.request('POST', path, expected_status, body, token)
        assert got['error']['code'] == expected_code, (got['error']['code'], expected_code)
        return got

    first = eventually(lambda: s if (s := state())['safety']['standstill_confirmed'] else None)
    assert first['capabilities']['estop_reset'] and first['capabilities']['task_resume']
    lease = acquire(operator)
    fields = fields_for(lease)
    request = write(state()['safety']['revision'], **fields)
    code(reset_uri, 403, request, observer, 'FORBIDDEN')
    code(reset_uri, 409, request, other_operator, 'LEASE_EXPIRED')
    code(reset_uri, 409, request, operator, 'ESTOP_NOT_LATCHED')
    for active in (True, False):
        soft_request = write(state()['safety']['revision'], active=active, **fields)
        code('/safety/estop/soft', 403, soft_request, observer, 'FORBIDDEN')
        code('/safety/estop/soft', 409, soft_request, other_operator, 'LEASE_EXPIRED')

    def renew():
        lease_write(lease, operator, 'renew')

    def safety_when(check):
        return eventually(lambda: s if check(s := state()['safety']) else None)

    def goal():
        current = state()
        body = write(current['control']['revision'], **fields, type='navigate_to_pose',
                     binding=current['localization']['binding'],
                     goal={'x_m': 1.25, 'y_m': -.4, 'yaw_rad': .3})

        def submit_when_ready():
            reply = client.request('POST', '/tasks', (202, 503), body, operator)
            if 'task' in reply:
                return reply['task']
            assert reply['error']['code'] == 'NOT_READY'
            return None

        # DDS action discovery can complete after the first drive health sample.
        return eventually(submit_when_ready, timeout=2.)

    def task(path):
        return client.request('GET', path, 200, token=observer)['task']

    def task_when(path, check):
        return eventually(lambda: t if check(t := task(path)) else None)

    def reset_body():
        return write(state()['safety']['revision'], **fields)

    def resume_body(path):
        return write(task(path)['revision'], **fields)

    first_task = goal()
    assert not first_task['resume_allowed']
    path = '/tasks/' + first_task['task_id']
    resume_uri = path + '/resume'
    eventually(sim.moving)
    sim.standstill = False
    sim.estop = True
    active = safety_when(lambda s: s['estop_active'] is True)
    task_when(path, lambda t: t['status'] == 'WAIT_ESTOP' and t['resume_block_reason'] == 'ESTOP_ACTIVE')
    eventually(sim.locked)
    code(resume_uri, 409, resume_body(path), operator, 'ESTOP_ACTIVE')
    code(reset_uri, 409, write(active['revision'], **fields), operator, 'ESTOP_ACTIVE')
    sim.estop = False
    released = safety_when(lambda s: s['estop_active'] is False and s['estop_latched'] is True)
    code(reset_uri, 409, write(active['revision'], **fields), operator, 'STALE_REVISION')
    code(reset_uri, 409, write(released['revision'], **fields), operator, 'WAITING_FOR_STANDSTILL')

    sim.drive_enabled = False
    stale = safety_when(lambda s: not s['drive_feedback_fresh'])
    code(reset_uri, 409, write(stale['revision'], **fields), operator, 'DRIVE_FEEDBACK_STALE')
    sim.standstill = True
    sim.drive_enabled = True
    before = safety_when(lambda s: s['standstill_confirmed'] and s['estop_latched'])
    renew()

    # A persisted intent can survive an interrupted gateway call. It must never resend the reset.
    unknown = write(before['revision'], **fields)
    payload = json.dumps(['POST', reset_uri, unknown], separators=(',', ':'), sort_keys=True)
    with sqlite3.connect(identity / 'gateway.sqlite3') as db:
        actor = db.execute("SELECT principal FROM pairings WHERE terminal='operator-2b'").fetchone()[0]
        db.execute("INSERT INTO requests VALUES (?,?,?,'reset',0,'',?)",
                   (actor, unknown['request_id'], hashlib.sha256(payload.encode()).hexdigest(), int(time.time())))
    code(reset_uri, 503, unknown, operator, 'RESET_UNCONFIRMED')
    assert state()['safety']['estop_latched']

    cursor = state()['cursor']
    request = reset_body()
    receipt = client.request('POST', reset_uri, 200, request, operator)
    assert receipt['safety']['estop_latched'] is False
    assert receipt['safety']['velocity_source'] == 'NONE'
    assert int(receipt['safety']['revision']) > int(before['revision'])
    assert client.request('POST', reset_uri, 200, request, operator) == receipt
    code(reset_uri, 409, dict(request, expected_revision=receipt['safety']['revision']),
         operator, 'ID_CONFLICT')
    assert len(sim.goals) == 1 and sim.locked()
    task_when(path, lambda t: t['resume_block_reason'] == 'WAITING_FOR_GOAL_TERMINATION')
    code(resume_uri, 409, resume_body(path), operator, 'WAITING_FOR_GOAL_TERMINATION')
    print('PASS reset permissions, lease/version, active/stale/non-stationary rejection and zero hold', flush=True)

    with EventStream(client, observer, vehicle, cursor) as ws:
        delta = ws.until(lambda e: e.get('replace', {}).get('safety', {}).get('estop_latched') is False)
        resume_cursor = {'epoch': delta['epoch'], 'revision': delta['revision']}
    sim.cancel_can_finish = True
    with EventStream(client, observer, vehicle, resume_cursor) as ws:
        event = ws.until(lambda e: e.get('task_update', {}).get('resume_allowed') is True)
        ready = event['task_update']
        details = task(path)
        assert ready == details == state()['active_task']
        assert ready['resume_block_reason'] is None
        assert ready['status'] == 'WAIT_ESTOP' and len(sim.goals) == 1 and sim.locked()
        renew()
        req = write(ready['revision'], **fields)
        accepted = client.request('POST', resume_uri, 202, req, operator)
        assert accepted['task']['task_id'] == first_task['task_id']
        assert int(accepted['task']['execution_epoch']) == int(first_task['execution_epoch']) + 1
        assert accepted['task']['status'] == 'ACCEPTED' and not accepted['task']['resume_allowed']
        assert client.request('POST', resume_uri, 202, req, operator) == accepted
        eventually(sim.moving)
        assert len(sim.goals) == 2
        ws.until(lambda e: e.get('task_update', {}).get('status') == 'RUNNING'
                 and e['task_update']['execution_epoch'] == accepted['task']['execution_epoch']
                 and e['task_update']['feedback'])
        sim.standstill = False
        renew()
        cancel = write(task(path)['revision'], **fields)
        ack = client.request('POST', path + '/cancel', 202, cancel, operator)
        assert ack['task']['status'] == 'CANCELING'
        assert client.request('POST', path + '/cancel', 202, cancel, operator) == ack
        eventually(lambda: sim.locked() and len(sim.completed) == 2)
        assert task(path)['status'] == 'CANCELING'
        sim.standstill = True
        event = ws.until(lambda e: e.get('task_update', {}).get('status') == 'CANCELED')
        assert event['replace']['active_task'] is None
        assert event['task_update'] == task(path)
    print('PASS WSS replay, authoritative resume, same task/new Goal exactly once and cancel-to-standstill', flush=True)

    renew()
    second = goal()
    path = '/tasks/' + second['task_id']
    eventually(sim.moving)
    sim.estop = True
    safety_when(lambda s: s['estop_active'] is True)
    task_when(path, lambda t: t['status'] == 'WAIT_ESTOP')
    sim.estop = False
    safety_when(lambda s: s['standstill_confirmed'] and s['estop_latched'])
    renew()
    client.request('POST', reset_uri, 200, reset_body(), operator)
    renew_at = time.monotonic() + 1.

    def ready_before_binding_change(task_state):
        nonlocal renew_at
        if time.monotonic() >= renew_at:
            renew()
            renew_at = time.monotonic() + 1.
        return task_state['resume_allowed']

    # The short-stop window can outlive a single control lease interval.
    task_when(path, ready_before_binding_change)
    sim.binding = MapBinding(kind=1, map_id='yard-v1', version='9', coordinate_epoch=2)
    failed = task_when(path, lambda t: t['status'] == 'FAILED')
    assert failed['error']['code'] == 'MAP_BINDING_MISMATCH'
    code(path + '/resume', 409, write(failed['revision'], **fields), operator, 'MAP_BINDING_MISMATCH')
    assert len(sim.goals) == 3

    renew()
    sim.abort_next = True
    third = goal()
    path = '/tasks/' + third['task_id']
    failed = task_when(path, lambda t: t['status'] == 'FAILED')
    assert failed['result']['error']['details'] == {
        'nav2_error_code': 999, 'nav2_error_message': 'isolated Nav2 failure'}
    print('PASS old coordinate generation rejected and Nav2 error details exposed', flush=True)
