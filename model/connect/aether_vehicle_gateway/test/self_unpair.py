"""F4 on an isolated gateway, using real TLS, WSS, SQLite, and ROS lease output."""

from contextlib import closing
import hashlib
import json
import secrets
import time
import uuid

from client import Connection, EventStream
from live_gateway import eventually, fixture_database, fixture_session, stop, wait_https
from aether_task_executor.msg import ControlLease


def exercise(client, identity, args, node, gateway):
    path = '/session/unpair'
    vehicle = args.vehicle
    a = fixture_session(identity, client, 'f4-operator', 'operator')
    b = fixture_session(identity, client, 'f4-observer', 'observer')
    c = fixture_session(identity, client, 'f4-auditor', 'observer')
    received = []
    listener = node.create_subscription(ControlLease, '/task_executor/control_lease', received.append, 10)

    def snapshot(session, code=200):
        return client.request('GET', '/state', code, token=session['access_token'])

    def body():
        return {'vehicle_id': vehicle, 'request_id': str(uuid.uuid4()), 'receipt_key': secrets.token_hex(32)}

    def write(payload, code, session=None):
        return client.request('POST', path, code, payload, session['access_token'] if session else None)

    def expect_receipt(reply, request, terminal):
        assert reply == {'vehicle_id': vehicle, 'request_id': request['request_id'],
                         'terminal_id': terminal, 'status': 'UNPAIRED'}

    def wait_closed(stream):
        try:
            stream.until(lambda event: event.get('type') == 'resync_required', 4)
        except EOFError:
            return
        try:
            stream.receive()
        except EOFError:
            return
        raise AssertionError('Revoked stream retained application events after resync')

    def disconnected(session):
        if snapshot(session, (200, 401)).get('error', {}).get('code') == 'UNAUTHORIZED':
            return True
        return None

    ready = eventually(lambda: state if (state := snapshot(c))['localization']['ready'] else None)
    assert ready['capabilities']['self_unpair'] is True
    missing = body()
    assert write(missing, 401)['error']['code'] == 'UNAUTHORIZED'
    assert write(dict(missing, terminal_id='f4-operator'), 422, c)['error']['code'] == 'INVALID_ARGUMENT'
    assert write(dict(missing, receipt_key='A' * 64), 422, c)['error']['code'] == 'INVALID_ARGUMENT'
    invalid_session = {'access_token': secrets.token_hex(32)}
    assert write(missing, 401, invalid_session)['error']['code'] == 'UNAUTHORIZED'
    assert snapshot(c)['vehicle_id'] == vehicle
    lease = client.request('POST', '/control/leases', 201, {
        'vehicle_id': vehicle, 'request_id': str(uuid.uuid4()),
        'expected_revision': snapshot(c)['control']['revision']}, a['access_token'])
    epoch = int(lease['lease_epoch'])
    eventually(lambda: any(message.active and message.lease_epoch == epoch for message in received))

    b_request = body()
    with EventStream(client, b['access_token'], vehicle) as b_stream, \
            EventStream(client, c['access_token'], vehicle) as c_stream:
        b_reply = write(b_request, 200, b)
        expect_receipt(b_reply, b_request, 'f4-observer')
        wait_closed(b_stream)
        assert c_stream.until(lambda e: e['type'] == 'heartbeat')['vehicle_id'] == vehicle
    control = snapshot(a)['control']
    assert control['holder_terminal_id'] == 'f4-operator' and control['revision'] == lease['control_revision']
    assert snapshot(b, 401)['error']['code'] == 'UNAUTHORIZED'
    assert write(b_request, 200) == b_reply
    assert write(dict(b_request, receipt_key=secrets.token_hex(32)), 401, c)['error']['code'] == 'UNAUTHORIZED'
    assert snapshot(c)['vehicle_id'] == vehicle
    print('PASS observer self-unpair, proof validation, existing lease and other WSS preserved', flush=True)

    renew = {'vehicle_id': vehicle, 'request_id': str(uuid.uuid4()), 'renew_seq': '1',
             'expected_revision': control['revision'], 'lease_id': lease['lease_id'],
             'lease_epoch': lease['lease_epoch']}
    client.request('POST', f"/control/leases/{lease['lease_id']}/renew", 200, renew, a['access_token'])
    a_request = body()
    with fixture_database(identity) as db:
        db.executemany("INSERT INTO requests VALUES ('unpair-quota-test',?,'test','task',202,'{}',?)",
                       ((str(i), int(time.time())) for i in range(16384)))
    with EventStream(client, a['access_token'], vehicle) as a_stream:
        # Send the original operation and abandon the connection before reading its response.
        headers = {'Content-Type': 'application/json', 'Authorization': 'Bearer ' + a['access_token']}
        with closing(Connection(client.host, client.port, client.fingerprint)) as wire:
            wire.request('POST', '/api/v1' + path, json.dumps(a_request), headers)
        eventually(lambda: disconnected(a))
        wait_closed(a_stream)
    latest = snapshot(c)['control']
    assert latest['holder_terminal_id'] is None and int(latest['revision']) == int(control['revision']) + 1
    eventually(lambda: any(not message.active and message.lease_epoch == epoch and
                           message.revision == int(latest['revision']) for message in received))
    for session in (a, b):
        result = client.request('POST', '/session/refresh', 401, {
            'vehicle_id': vehicle, 'refresh_token': session['refresh_token']})
        assert result['error']['code'] == 'UNAUTHORIZED'
    a_reply = write(a_request, 200)
    expect_receipt(a_reply, a_request, 'f4-operator')
    with fixture_database(identity) as db:
        assert db.execute('SELECT count(*) FROM sessions').fetchone()[0] == 1
        saved = db.execute('SELECT proof_digest,expires FROM unpair_receipts WHERE id=?',
                           (a_request['request_id'],)).fetchone()
        expected = hashlib.sha256(('self-unpair:' + a_request['receipt_key']).encode()).hexdigest()
        assert saved[0] == expected and 604790 <= saved[1] - int(time.time()) <= 604800
        assert db.execute('SELECT count(*) FROM requests WHERE id=?',
                          (a_request['request_id'],)).fetchone()[0] == 0
    print('PASS full business ledger, lost HTTP response, access/refresh/WSS revocation and real ROS lease release',
          flush=True)

    stop(gateway[0])
    gateway[0] = gateway[1]()
    wait_https(client)
    assert write(a_request, 200) == a_reply and write(b_request, 200) == b_reply
    assert snapshot(c)['control']['holder_terminal_id'] is None
    assert snapshot(a, 401)['error']['code'] == 'UNAUTHORIZED'
    with fixture_database(identity) as db:
        db.execute('UPDATE unpair_receipts SET expires=? WHERE id=?',
                   (int(time.time()), b_request['request_id']))
        db.executemany('INSERT INTO unpair_receipts VALUES (?,?,?,?)',
                       ((str(uuid.uuid4()), 'f' * 64, 'quota-fixture', int(time.time()) + 60)
                        for _ in range(4095)))
    assert write(b_request, 401)['error']['code'] == 'UNAUTHORIZED'
    c_request = body()
    assert write(c_request, 429, c)['error']['code'] == 'UNPAIR_QUOTA_EXCEEDED'
    assert snapshot(c)['vehicle_id'] == vehicle and write(a_request, 200) == a_reply
    with fixture_database(identity) as db:
        db.execute("UPDATE unpair_receipts SET expires=0 WHERE terminal='quota-fixture'")
    expect_receipt(write(c_request, 200, c), c_request, 'f4-auditor')
    assert snapshot(c, 401)['error']['code'] == 'UNAUTHORIZED'
    assert node.destroy_subscription(listener)
    print('PASS restart replay, seven-day expiration, separate receipt quota and expired-row pruning', flush=True)
