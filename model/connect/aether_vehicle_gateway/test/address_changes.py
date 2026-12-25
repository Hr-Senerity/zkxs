"""Exercise the real TLS/WSS gateway in the isolated run_address_changes.sh fixture."""
import argparse
from contextlib import closing
import json
import os
from pathlib import Path
import socket
import subprocess
import time

from client import Client, EventStream
from live_gateway import clean_identity, eventually, fixture_session, setup_identity, stop
import yaml


VEHICLE = 'aether-address-fixture'
PORT = 18497
FIRST = '198.18.1.20'
SECOND = '198.18.2.20'
CHANGED = '198.18.1.21'
VIRTUAL = '198.18.3.20'


def status(path):
    try:
        with closing(socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)) as client:
            client.settimeout(.5)
            client.connect(str(path))
            with client.makefile('rb') as stream:
                return {item['address'] for item in json.load(stream)['addresses']}
    except (OSError, ValueError):
        return None


def listening(address):
    try:
        with socket.create_connection((address, PORT), .25):
            return True
    except OSError:
        return False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('gateway', type=Path)
    parser.add_argument('root', type=Path)
    args = parser.parse_args()
    if os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
        parser.error('Requires an isolated ROS discovery range.')
    identity = args.root / 'identity'
    pin = setup_identity(identity, '127.0.0.1')
    discovery = identity / 'discovery.sock'

    def step(name):
        (args.root / f'{name}.request').touch()
        eventually((args.root / f'{name}.done').is_file, 15)

    def launch(automatic, addresses, interfaces=()):
        params = dict(vehicle_id=VEHICLE, vehicle_name=VEHICLE, port=PORT,
                      identity_directory=str(identity), auto_bind_ipv4=automatic,
                      bind_addresses=addresses, discovery_status=True)
        if interfaces:
            params['bind_interfaces'] = list(interfaces)
        config = args.root / 'gateway.yaml'
        config.write_text(yaml.safe_dump({'aether_vehicle_gateway': {'ros__parameters': params}}))
        with (args.root / 'gateway.log').open('ab') as log:
            return subprocess.Popen([str(args.gateway), '--ros-args', '-r',
                                     '__node:=aether_vehicle_gateway', '--params-file', str(config)],
                                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    def expect(*addresses):
        expected = set(addresses)
        eventually(lambda: status(discovery) == expected, 8)
        assert all(listening(address) for address in addresses)

    process = launch(True, ['127.0.0.1'])
    try:
        eventually(lambda: listening('127.0.0.1'), 8)
        expect()
        loopback = Client(PORT, pin)
        token = fixture_session(identity, loopback, 'address-observer', 'observer')['access_token']

        def state(address):
            reply = Client(PORT, pin, address).request('GET', '/state', 200, token=token)
            assert reply['vehicle_id'] == VEHICLE
            return reply['localization']['binding']

        original = state('127.0.0.1')
        print('PASS offline startup: authenticated loopback, zero advertised addresses', flush=True)
        step('dual')
        expect(FIRST, SECOND)
        assert listening('127.0.0.1') and not listening(VIRTUAL)
        assert state(FIRST) == state(SECOND) == original
        step('browse_dual')
        with closing(EventStream(Client(PORT, pin, SECOND), token, VEHICLE)) as stream:
            before = stream.until(lambda event: event.get('type') == 'heartbeat')
            step('renumber')
            expect(CHANGED, SECOND)
            assert not listening(FIRST) and not listening(VIRTUAL)
            assert state(CHANGED) == original
            step('browse_renumber')
            after = stream.until(lambda event: event.get('type') == 'heartbeat')
            assert before['vehicle_id'] == after['vehicle_id'] == VEHICLE
            assert process.poll() is None
            print('PASS IPv4 changes: matching HTTPS/discovery; existing second-address WSS survives',
                  flush=True)
        step('offline')
        expect()
        assert state('127.0.0.1') == original and process.poll() is None
        step('browse_offline')
        print('PASS both links down: endpoints withdrawn, gateway PID and loopback survive', flush=True)
    finally:
        stop(process)

    step('dual_again')
    process = launch(True, ['127.0.0.1'], ['edge1'])
    try:
        expect(SECOND)
        assert not listening(CHANGED) and not listening(VIRTUAL)
        print('PASS auto interface allowlist excludes another eligible link', flush=True)
    finally:
        stop(process)
    process = launch(False, ['127.0.0.1', VIRTUAL])
    try:
        expect(VIRTUAL)
        assert not listening(CHANGED) and not listening(SECOND)
        assert state(VIRTUAL) == original
        step('browse_fixed')
        print('PASS fixed explicit virtual IPv4 retains TLS, discovery and identity', flush=True)
    finally:
        stop(process)
        clean_identity(identity)


if __name__ == '__main__':
    main()
