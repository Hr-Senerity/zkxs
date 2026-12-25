"""Exercise the installed core launch with a PTY board and a real NX host snapshot."""

from argparse import ArgumentParser
from contextlib import ExitStack
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
from tempfile import TemporaryDirectory
import time
import uuid

import yaml

from client import Client, EventStream
from live_gateway import clean_identity, eventually, fixture_session, setup_identity, wait_https
from track_p1 import Board, MODEL, RADIUS, TRACK


def isolated_track_launch(prefix, board, env):
    # Only use the verified slave itself, never follow a later serial symlink change.
    serial = Path(os.ttyname(board.slave))
    if (serial.parent != Path('/dev/pts') or not serial.name.isdecimal()
            or not serial.samefile(board.path)):
        raise RuntimeError('Expected the test Board PTY')

    def find_share():
        return Path(subprocess.check_output(
            ['ros2', 'pkg', 'prefix', '--share', 'track_launch'], env=env, text=True).strip())

    share = prefix / 'share/track_launch'
    # Dereference symlink-install entries before editing either YAML file.
    shutil.copytree(find_share(), share, symlinks=False)
    marker = prefix / 'share/ament_index/resource_index/packages/track_launch'
    marker.parent.mkdir(parents=True)
    marker.touch()
    config = share / 'robot_core/config'
    (config / 'startup.yaml').write_text(yaml.safe_dump({'devices': {
        'track_drive': {'startup': 'auto'},
        'lidar': {'startup': 'disabled'},
        'orbbec': {'startup': 'disabled'},
        'sensor_kit': {'startup': 'disabled'},
    }}))
    (config / 'devices/track_sdk.yaml').write_text(yaml.safe_dump({'track_sdk': {'ros__parameters': {
        'serial_device': str(serial), 'model_code': MODEL, 'wheel_radius_m': RADIUS,
        'chassis_type': 'diff_t', 'control_modes': ['steering'],
        'wheel_track_m': TRACK, 'body_estop_configured': 1,
    }}}))
    env['AMENT_PREFIX_PATH'] = os.pathsep.join([str(prefix), env['AMENT_PREFIX_PATH']])
    launch = share / 'robot_core/robot_core.launch.py'
    if find_share() != share or not launch.is_file():
        raise RuntimeError('Core and its children must resolve the private track_launch copy')
    return launch


def stop_core(process):
    if process.poll() is None:
        # The launch process handles signaling its children. Avoid delivering SIGINT twice.
        process.send_signal(signal.SIGINT)
        process.wait(timeout=30)


def check_resources(client, vehicle, token, source, snapshot, state):
    def write(sample):
        candidate = snapshot.with_suffix('.new')
        candidate.write_text(json.dumps(sample))
        candidate.replace(snapshot)

    fields = ('cpu_pct', 'memory_pct', 'cpu_temp_c', 'gpu_temp_c')

    def fresh():
        try:
            sample = json.loads(source.read_text())
        except FileNotFoundError:
            return None
        return sample if all(sample[k] is not None for k in fields) else None

    original = eventually(fresh)
    assert all(isinstance(original[k], (float, int)) for k in fields)
    assert all(0 <= original[k] <= 100 for k in fields[:2])
    assert datetime.fromisoformat(original['sampled_at']).tzinfo == timezone.utc
    write(original)
    accepted = state()['nx_resources']
    assert accepted['sampled_at'] == original['sampled_at']
    assert accepted['gpu_pct'] == original.get('gpu_pct')
    with EventStream(client, token, vehicle, state()['cursor']) as stream:
        full = dict(eventually(fresh), gpu_pct=0)
        write(full)
        assert state()['nx_resources']['gpu_pct'] == 0
        assert stream.until(lambda event: event['type'] == 'heartbeat' and
                            (event['nx_resources'] or {}).get('gpu_pct') == 0)
        write(dict(full, gpu_pct=101))
        assert state()['nx_resources']['gpu_pct'] is None
        missing = dict(full, gpu_temp_c=None)
        del missing['gpu_pct']
        write(missing)
        for _ in range(5):
            heartbeat = stream.until(lambda event: event['type'] == 'heartbeat')
            assert heartbeat['nx_resources']['gpu_temp_c'] is None
            assert heartbeat['nx_resources']['gpu_pct'] is None
            assert heartbeat['nx_resources']['cpu_pct'] == missing['cpu_pct']
            assert heartbeat['nx_resources']['sampled_at'] == missing['sampled_at']
        snapshot.unlink()
        absent = stream.until(lambda e: e['type'] == 'heartbeat' and e['nx_resources'] is None)
        assert absent['vehicle_id'] == vehicle and state()['nx_resources'] is None
        write(eventually(fresh))
        stream.until(lambda e: e['type'] == 'heartbeat' and e['nx_resources'] is not None)
    print('PASS host metrics, GPU usage, missing fields, stable last sample and absent/recovered snapshot')


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('--directory', type=Path, required=True)
    parser.add_argument('--host-snapshot', type=Path, required=True)
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '208' or \
            os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
        parser.error('Use isolated loopback ROS domain 208')
    directory = args.directory.resolve()
    directory.mkdir(mode=0o700)
    vehicle, port = 'aether-p0-business-208', 18468
    identity = directory / 'identity'
    snapshot = directory / 'snapshot.json'
    client_host = '127.0.0.1'
    client = Client(port, setup_identity(identity, client_host))
    with ExitStack() as cleanup:
        cleanup.callback(clean_identity, identity)
        board = Board(directory)
        cleanup.callback(board.close)
        env = dict(os.environ, AETHER_GATEWAY_IDENTITY=str(identity), AETHER_VEHICLE_ID=vehicle,
                   AETHER_GATEWAY_NAME='P0 isolated business', AETHER_GATEWAY_PORT=str(port),
                   AETHER_GATEWAY_ADDRESSES=client_host,
                   AETHER_TASK_STATE_FILE=str(directory / 'task.cbor'),
                   AETHER_NX_SNAPSHOT_PATH=str(snapshot),
                   AETHER_NAVIGATION_MAP_FILE='')
        prefix = cleanup.enter_context(TemporaryDirectory(dir=directory))
        launch = isolated_track_launch(Path(prefix), board, env)
        log = cleanup.enter_context((directory / 'core.log').open('w'))
        process = subprocess.Popen(['ros2', 'launch', str(launch)], env=env,
                                   stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        cleanup.callback(stop_core, process)
        wait_https(client, lambda: process.poll() is not None)
        assert process.poll() is None, f'Core launch exited. See {directory / "core.log"}'
        token = fixture_session(identity, client, 'p0-operator', 'operator')['access_token']

        def state():
            return client.request('GET', '/state', 200, token=token)

        def post(path, status, revision, **payload):
            return client.request('POST', path, status, dict(vehicle_id=vehicle,
                                  expected_revision=revision, request_id=str(uuid.uuid4()),
                                  **payload), token)

        def when(condition, timeout=10):
            return eventually(lambda: value if condition(value := state()) else None, timeout)

        def lease_call(path, expected, **payload):
            return post(path, expected, state()['control']['revision'], **payload)

        def release(fields):
            route = f'/control/leases/{fields["lease_id"]}/release'

            def released():
                response = lease_call(route, (200, 409), **fields)
                code = response.get('error', {}).get('code')
                assert code in (None, 'STALE_REVISION', 'LEASE_EXPIRED'), response
                return code != 'STALE_REVISION'

            eventually(released, 4)

        def command(action, target, error=None):
            current = state()
            lease = lease_call('/control/leases', 201)
            fields = {key: lease[key] for key in ('lease_id', 'lease_epoch')}
            body = dict(vehicle_id=vehicle, expected_revision=current['program']['revision'],
                        request_id=str(uuid.uuid4()), action=action, **fields)
            ack = client.request('POST', '/programs/action', 202, body, token)
            assert ack['program']['job']['status'] == 'ACCEPTED'
            assert client.request('POST', '/programs/action', 202, body, token) == ack
            conflicting = dict(body, action='stop' if action == 'start' else 'start')
            assert client.request('POST', '/programs/action', 409, conflicting, token)[
                'error']['code'] == 'ID_CONFLICT'
            release(fields)
            route = f'/programs/jobs/{body["request_id"]}'

            def terminal():
                program = client.request('GET', route, 200, token=token)['program']
                return program if program['job']['status'] != 'ACCEPTED' else None

            result = eventually(terminal, 85)
            assert result['job']['status'] == ('FAILED' if error else 'SUCCEEDED'), result
            assert result['job']['error_code'] == error and result['state'] == target, result
            when(lambda value: value['program'] == result)
            print('PASS', action, result['job']['status'], result['state'], result['job']['error_code'])
            return route, result

        initial = when(lambda value: value['capabilities']['program_control'] and
                       value['health']['chassis'] == 'ONLINE')
        assert initial['program']['state'] == 'STOPPED'
        assert not initial['capabilities']['localization_mode_control']
        assert initial['nx_resources'] is None
        check_resources(client, vehicle, token, args.host_snapshot, snapshot, state)

        old_route, old_result = command('start', 'RUNNING')
        when(lambda value: value['capabilities']['localization_mode_control'])
        assert state()['mode'] == 'STANDBY' and state()['localization']['binding'] is None
        assert state()['health']['navigation'] == 'UNAVAILABLE'
        service = subprocess.check_output([
            'ros2', 'service', 'call', '/mola_runtime_param_get',
            'mola_msgs/srv/MolaRuntimeParamGet', '{}',
        ], text=True, timeout=12)
        assert 'active: false' in service, service
        print('PASS real MOLA starts inactive, mode capability opens independently of navigation readiness')

        lease = lease_call('/control/leases', 201)
        fields = {key: lease[key] for key in ('lease_id', 'lease_epoch')}
        receipt = lease_call('/localization/mode', 202, mode='disabled', **fields)['job']
        release(fields)

        def mode_done():
            job = client.request('GET', '/jobs/' + receipt['job_id'], 200, token=token)['job']
            return job if job['status'] in ('SUCCEEDED', 'FAILED') else None

        result = eventually(mode_done, 18)
        assert result['status'] == 'SUCCEEDED', result
        assert result['requested_mode'] == 'disabled' and state()['program']['state'] == 'RUNNING'
        print('PASS localization mode command succeeds and preserves running business group')

        board.state_enabled = False
        when(lambda value: value['health']['chassis'] == 'UNKNOWN')
        command('stop', 'RUNNING', 'PROGRAM_STOP_UNCONFIRMED')
        board.state_enabled = True
        when(lambda value: value['health']['chassis'] == 'ONLINE')

        command('restart', 'RUNNING')
        assert client.request('GET', old_route, 200, token=token)['program'] == old_result
        when(lambda value: value['capabilities']['localization_mode_control'])
        assert state()['mode'] == 'STANDBY'
        assert state()['health']['chassis'] == 'ONLINE' and process.poll() is None
        controllers = re.findall(r'\[controller_server-\d+\]: process started with pid \[(\d+)\]',
                                 (directory / 'core.log').read_text())
        assert len(controllers) == 2 and controllers[0] != controllers[1], controllers
        assert not Path('/proc', controllers[0]).exists()
        assert b'controller_server' in Path('/proc', controllers[1], 'cmdline').read_bytes()
        os.kill(int(controllers[1]), signal.SIGTERM)
        when(lambda value: value['program']['state'] == 'UNKNOWN', 20)
        print('PASS restart replaces the old Nav2 process, then reports runtime process loss')
        command('stop', 'STOPPED')
        when(lambda value: not value['capabilities']['localization_mode_control'])
        assert state()['health']['chassis'] == 'ONLINE' and process.poll() is None
        zero = subprocess.check_output([
            'ros2', 'topic', 'echo', '--once', '/control/cmd_vel', 'geometry_msgs/msg/TwistStamped',
        ], text=True, timeout=12)
        twist = yaml.safe_load(zero.split('\n---', 1)[0])['twist']
        assert twist['linear']['x'] == 0 and twist['angular']['z'] == 0, twist
        assert all(abs(v) < 1e-6 and abs(w) < 1e-6 for _, _, v, w in board.commands), board.commands[-4:]
        print('PASS isolated PTY stays online throughout business transitions, core launch unchanged')


if __name__ == '__main__':
    main()
