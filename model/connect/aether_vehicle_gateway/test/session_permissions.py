"""Per-terminal authorization on established V1 state sockets, in an isolated ROS domain."""

import time
import uuid

from client import EventStream
from live_gateway import eventually, fixture_database, fixture_session
from aether_task_executor.msg import ControlLease


def exercise(client, identity, vehicle, node):
    a = fixture_session(identity, client, 'role-a', 'operator')
    b = fixture_session(identity, client, 'role-b', 'observer')
    with fixture_database(identity) as db:
        assert db.execute("UPDATE pairings SET code_pair=1 WHERE terminal='role-a'").rowcount == 1
    a = client.request('POST', '/session/refresh', 200,
                       {'vehicle_id': vehicle, 'refresh_token': a['refresh_token']})
    assert set(a['permissions']) == {'state:read', 'preview:read', 'task:write',
                                     'program:write', 'fleet:view:read', 'fleet:view:publish'}
    assert set(b['permissions']) == {'state:read', 'preview:read'}
    leases = []
    listener = node.create_subscription(ControlLease, '/task_executor/control_lease', leases.append, 10)

    def snapshot():
        return client.request('GET', '/state', 200, token=b['access_token'])

    def set_role(role):
        with fixture_database(identity) as db:
            assert db.execute("UPDATE pairings SET role=? WHERE terminal='role-a'",
                              (role,)).rowcount == 1

    def check(stream, session, expected):
        def got_heartbeat(event):
            if event['type'] != 'heartbeat':
                assert 'permissions' not in event and 'permissions' not in event.get('replace', {})
                return False
            assert event['vehicle_id'] == vehicle
            assert event['terminal_id'] == session['terminal_id']
            assert 'access_token' not in event and 'refresh_token' not in event
            return event['permissions'] == expected
        stream.until(got_heartbeat, timeout=2.8)

    eventually(lambda: snapshot()['localization']['ready'] and leases)
    with EventStream(client, a['access_token'], vehicle) as first, \
            EventStream(client, b['access_token'], vehicle) as second:
        check(first, a, a['permissions'])
        check(second, b, b['permissions'])
        started = time.monotonic()
        lease = client.request('POST', '/control/leases', 201, {
            'vehicle_id': vehicle, 'request_id': str(uuid.uuid4()),
            'expected_revision': snapshot()['control']['revision']}, a['access_token'])
        assert lease['ttl_ms'] == 3000
        epoch = int(lease['lease_epoch'])
        eventually(lambda: leases[-1].active and leases[-1].lease_epoch == epoch, 1)
        assert snapshot()['control']['holder_terminal_id'] == 'role-a'
        set_role('observer')
        eventually(lambda: not leases[-1].active and leases[-1].lease_epoch == epoch, 1)
        cleared = snapshot()['control']
        assert time.monotonic() - started < 2
        assert cleared['holder_terminal_id'] is None and cleared['expires_at'] is None
        assert int(cleared['revision']) == int(lease['control_revision']) + 1
        change = second.until(lambda msg: msg.get('replace', {}).get('control') == cleared)
        assert not {'permissions', 'terminal_id'}.intersection(change['replace'])
        check(first, a, ['state:read', 'fleet:view:read', 'preview:read'])
        check(second, b, b['permissions'])
        state = client.request('GET', '/state', 200, token=a['access_token'])
        assert 'permissions' not in state and 'terminal_id' not in state
        denied = client.request('POST', '/control/leases', 403, {
            'vehicle_id': vehicle, 'request_id': str(uuid.uuid4()),
            'expected_revision': state['control']['revision']}, a['access_token'])
        assert denied['error']['code'] == 'FORBIDDEN'
        set_role('operator')
        expired = client.request('POST', '/control/leases/' + lease['lease_id'] + '/renew', 409, {
            'vehicle_id': vehicle, 'request_id': str(uuid.uuid4()), 'renew_seq': '1',
            'expected_revision': cleared['revision'], 'lease_epoch': lease['lease_epoch'],
            'lease_id': lease['lease_id']}, a['access_token'])
        assert expired['error']['code'] == 'LEASE_EXPIRED'
        check(first, a, a['permissions'])
        check(second, b, b['permissions'])
        assert snapshot()['control'] == cleared and not leases[-1].active
        node.destroy_subscription(listener)
        print('PASS live lease revoked before TTL, ROS inactive, peer holder cleared, old renew refused after upgrade', flush=True)
        print('PASS same WSS downgrade, denied write, upgrade and independent second terminal', flush=True)

        # Rotate A's credential. Its old stream must close and B must survive.
        fresh = client.request('POST', '/session/refresh', 200,
                               {'vehicle_id': vehicle, 'refresh_token': a['refresh_token']})
        assert fresh['permissions'] == a['permissions']
        deadline = time.monotonic() + 2.8
        try:
            while time.monotonic() < deadline:
                assert first.receive()['type'] != 'heartbeat'
        except EOFError:
            pass
        else:
            raise AssertionError('Previous token still has an open socket')
        check(second, b, b['permissions'])
        print('PASS token rotation closes old stream and leaves peer active', flush=True)

    for path in ('/map/stream', '/media'):
        with EventStream(client, b['access_token'], vehicle, path=path) as stream:
            beat = stream.until(lambda message: message['type'] == 'heartbeat')
            assert not {'terminal_id', 'permissions', 'nx_resources'}.intersection(beat)
    print('PASS no session projection on map or media heartbeat', flush=True)
