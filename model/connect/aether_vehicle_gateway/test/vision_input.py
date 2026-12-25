"""A3: real Task and gateway, controlled Vision status, no physical input or motion."""

import uuid

from aether_task_executor.msg import VisionCommand, VisionEndpoint

from client import EventStream
from live_gateway import eventually


def exercise(client, identity, args, node, fixture_session):
    token = fixture_session(identity, client, 'vision-input-operator', 'operator')['access_token']
    pub = node.create_publisher(VisionEndpoint, '/vision/control/status', 1)
    command = VisionCommand()
    locked_generation = None

    def receive(value):
        nonlocal command
        if value.vehicle_id == args.vehicle:
            command = value

    def heartbeat():
        c = command
        pub.publish(VisionEndpoint(
            vehicle_id=args.vehicle, stamp=node.get_clock().now().to_msg(),
            endpoint_id='isolated-input', controller_id=c.controller_id, generation=c.generation,
            vision_id=c.vision_id, available_vision_ids=[1, 2],
            status=VisionEndpoint.READY if c.vision_id else VisionEndpoint.STOPPED,
            input_locked=c.generation == locked_generation))

    node.create_subscription(VisionCommand, '/vision/control/command', receive, 1)
    timer = node.create_timer(.04, heartbeat)

    def state():
        return client.request('GET', '/state', 200, token=token)

    def write(**fields):
        return dict(vehicle_id=args.vehicle, request_id=str(uuid.uuid4()),
                    expected_revision=state()['control']['revision'], **fields)

    def wait_phase(phase, target):
        return eventually(lambda: s if (s := state())['vision']['phase'] == phase
                          and s['vision']['current_vision_id'] == target else None)

    eventually(lambda: state()['safety']['standstill_confirmed'])
    assert wait_phase('IDLE', None)['vision']['input_error_code'] is None
    lease = client.request('POST', '/control/leases', 201, write(), token)
    fields = {k: lease[k] for k in ('lease_id', 'lease_epoch')}
    path = '/control/leases/' + lease['lease_id']
    try:
        def select(feature, active=True):
            body = write(vision_id=feature, active=active, **fields)
            client.request('POST', '/vision', 202, body, token)
            return body['request_id']

        request = select(1)
        snap = wait_phase('RUNNING', 1)
        before = snap['vision']
        assert before['request_id'] == request and before['result'] == 'SUCCEEDED'
        assert before['error_code'] is None and before['input_error_code'] is None
        with EventStream(client, token, args.vehicle, snap['cursor']) as events:
            locked_generation = command.generation
            locked = dict(before, input_error_code='INPUT_TIMEOUT')
            events.until(lambda e: e.get('replace', {}).get('vision') == locked)
            assert state()['vision'] == locked
            assert client.request('GET', '/vision', 200, token=token)['vision'] == locked
            client.request('POST', path + '/renew', 200, write(renew_seq='1', **fields), token)
            select(2)
            events.until(lambda e: e.get('replace', {}).get('vision', {}).get('input_error_code', '') is None)
            assert wait_phase('RUNNING', 2)['vision']['input_error_code'] is None
            select(2, False)
            assert wait_phase('IDLE', None)['vision']['input_error_code'] is None
    finally:
        client.request('POST', path + '/release', 200, write(**fields), token)
        timer.cancel()
    assert wait_phase('UNAVAILABLE', None)['vision']['input_error_code'] is None
    print('PASS Vision input lock, unchanged operation, WSS delta, switch, stop and expiry')
