"""Exercise lease replay and ledger saturation against the isolated HTTPS gateway."""

from contextlib import closing
import json
import time
import uuid

from client import Connection
from live_gateway import eventually, fixture_database, fixture_session, stop, wait_https
from zkxs_task_executor.msg import MapBinding


BUSINESS_LIMIT = 16384


def exercise(client, identity, args, sim, gateway):
    token = fixture_session(identity, client, 'renewal-operator', 'operator')['access_token']
    other = fixture_session(identity, client, 'renewal-other', 'operator')['access_token']
    observer = fixture_session(identity, client, 'renewal-observer', 'observer')['access_token']
    vehicle = args.vehicle
    acquire_uri = '/control/leases'

    def state():
        return client.request('GET', '/state', 200, token=token)

    def body(revision, **fields):
        return dict(vehicle_id=vehicle, request_id=str(uuid.uuid4()), expected_revision=revision, **fields)

    def take():
        lease = client.request('POST', acquire_uri, 201, body(state()['control']['revision']), token)
        assert lease['lease_renew_sequence'] is True and lease['ttl_ms'] == 3000
        fields = {key: lease[key] for key in ('lease_id', 'lease_epoch')}
        return acquire_uri + '/' + lease['lease_id'], lease['control_revision'], fields

    def write(uri, status, payload, key=token):
        return client.request('POST', uri, status, payload, key)

    def denied(uri, status, code, payload, key=token):
        assert write(uri, status, payload, key)['error']['code'] == code

    def count():
        with fixture_database(identity) as db:
            return db.execute("SELECT count(*) FROM requests WHERE intent<>'lease_release'").fetchone()[0]

    eventually(lambda: state()['localization']['ready'] and state()['health']['drive'] == 'READY')
    base, revision, fields = take()
    renew = base + '/renew'
    first = body(revision, renew_seq='1', **fields)
    denied(renew, 403, 'FORBIDDEN', first, observer)
    denied(renew, 409, 'LEASE_EXPIRED', first, other)
    denied(renew, 409, 'LEASE_EXPIRED', dict(first, lease_epoch='0'))
    denied(renew, 409, 'STALE_REVISION', dict(first, expected_revision='0'))
    for invalid in ('0', '01', '-1', 1, '18446744073709551616'):
        denied(renew, 422, 'INVALID_ARGUMENT', dict(first, renew_seq=invalid))
    receipt = write(renew, 200, first)
    assert receipt['renew_seq'] == '1' and write(renew, 200, first) == receipt
    denied(renew, 409, 'ID_CONFLICT', body(revision, renew_seq='1', **fields))
    denied(renew, 409, 'ID_CONFLICT', dict(first, extra='different'))
    denied(renew, 422, 'INVALID_ARGUMENT', body(revision, **fields))
    time.sleep(1.65)
    assert write(renew, 200, first) == receipt
    time.sleep(1.65)
    denied(renew, 409, 'LEASE_EXPIRED', first)
    print('PASS sequence validation, auth, scope, duplicate without TTL extension, expiration', flush=True)

    legacy_base, revision, fields = take()
    legacy = legacy_base + '/renew'
    old_first = body(revision, **fields)
    old_receipt = write(legacy, 200, old_first)
    assert 'renew_seq' not in old_receipt
    write(legacy, 200, body(revision, **fields))
    assert write(legacy, 200, old_first) == old_receipt
    denied(legacy, 409, 'ID_CONFLICT', dict(old_first, extra='changed'))
    time.sleep(1.65)
    assert write(legacy, 200, old_first) == old_receipt
    time.sleep(1.65)
    denied(legacy, 409, 'LEASE_EXPIRED', old_first)
    print('PASS old client compatibility, interleaved bounded replay and expiration', flush=True)

    base, revision, fields = take()
    renew = base + '/renew'
    first = body(revision, renew_seq='1', **fields)
    first_receipt = write(renew, 200, first)
    sim.binding = MapBinding(kind=1, map_id='yard-v1', version='9', coordinate_epoch=2)
    revision = eventually(lambda: r if (r := state()['control']['revision']) != revision else None)
    assert write(renew, 200, first) == first_receipt
    denied(renew, 409, 'STALE_REVISION',
           body(first['expected_revision'], renew_seq='5', **fields))
    assert write(renew, 200, body(revision, renew_seq='5', **fields))['renew_seq'] == '5'
    denied(renew, 409, 'LEASE_RENEW_STALE', first)
    print('PASS confirmed duplicate remains readable after a binding revision change', flush=True)
    before = count()
    headers = {'Content-Type': 'application/json', 'Authorization': 'Bearer ' + token}
    latest = BUSINESS_LIMIT + 7
    with closing(Connection(client.host, client.port, client.fingerprint)) as connection:
        for sequence in range(6, latest + 1):
            connection.request('POST', '/api/v1' + renew,
                               json.dumps(body(revision, renew_seq=str(sequence), **fields)), headers)
            response = connection.getresponse()
            payload = json.load(response)
            assert response.status == 200 and payload['renew_seq'] == str(sequence), (sequence, response.status)
    assert count() == before
    snapshot = state()
    navigation = body(revision, type='navigate_to_pose', binding=snapshot['localization']['binding'],
                      goal={'x_m': 1.25, 'y_m': -.4, 'yaw_rad': .3}, **fields)
    task = write('/tasks', 202, navigation)
    assert write('/tasks', 202, navigation) == task
    assert count() == before + 1
    print(f'PASS {latest - 3} real sequence renewals and real business write, renewals added zero rows',
          flush=True)

    with fixture_database(identity) as db:
        db.executemany("INSERT INTO requests VALUES ('quota-fixture',?,'seed','task',202,'{}',?)",
                       ((str(i), int(time.time())) for i in range(BUSINESS_LIMIT - count())))
    assert count() == BUSINESS_LIMIT
    denied('/tasks', 429, 'WRITE_QUOTA_EXCEEDED', dict(navigation, request_id=str(uuid.uuid4())))
    denied('/parameters', 429, 'WRITE_QUOTA_EXCEEDED',
           body(revision, group='box', expected_group_revision='1', values={}, **fields))
    assert write('/tasks', 202, navigation) == task
    still_live = body(revision, renew_seq=str(latest + 1), **fields)
    assert write(renew, 200, still_live)['renew_seq'] == str(latest + 1)
    release = base + '/release'
    release_body = body(revision, **fields)
    released = write(release, 200, release_body)
    assert released['control']['holder_terminal_id'] is None and count() == BUSINESS_LIMIT
    assert write(release, 200, release_body) == released
    denied(release, 409, 'ID_CONFLICT', dict(release_body, extra='changed'))
    denied(renew, 409, 'LEASE_EXPIRED', still_live)
    print('PASS full ledger rejects new writes, preserves business replay and permits renew and durable release',
          flush=True)

    with fixture_database(identity) as db:
        db.execute("DELETE FROM requests WHERE principal='quota-fixture'")
    new_base, new_revision, new_fields = take()
    assert write(release, 200, release_body) == released
    assert state()['control']['holder_terminal_id'] == 'renewal-operator'
    denied(renew, 409, 'LEASE_EXPIRED', still_live)
    new_renew = body(new_revision, renew_seq='1', **new_fields)
    write(new_base + '/renew', 200, new_renew)
    stop(gateway[0])
    gateway[0] = gateway[1]()
    wait_https(client)
    assert state()['control']['holder_terminal_id'] is None
    denied(new_base + '/renew', 409, 'LEASE_EXPIRED', new_renew)
    assert write(release, 200, release_body) == released
    print('PASS old release replay cannot change a new lease, gateway restart invalidates renewals',
          flush=True)
