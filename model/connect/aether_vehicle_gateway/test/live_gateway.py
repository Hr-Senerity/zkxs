"""Run inside the existing core container in an isolated ROS domain."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
import hashlib
import json
import os
from pathlib import Path
import secrets
import signal
import sqlite3
import stat
import ssl
import subprocess
import sys
import time
import uuid

from client import Client, EventStream

import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import TwistStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from aether_task_executor.msg import MapBinding, Readiness
from aether_velocity_arbiter.msg import DriveSafety


def eventually(callback, timeout=8.0):
    until = time.monotonic() + timeout
    while time.monotonic() < until:
        value = callback()
        if value:
            return value
        time.sleep(.05)
    raise AssertionError('Expected condition did not arrive')


def stop(process):
    if process.poll() is not None:
        return
    try:
        os.killpg(process.pid, signal.SIGINT)
    except ProcessLookupError:
        pass
    try:
        process.wait(timeout=6)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.wait(timeout=3)


def fixture_database(root):
    info = root.lstat()
    marker = root / ".isolated-test-identity"
    if (not stat.S_ISDIR(info.st_mode) or info.st_uid != os.geteuid()
            or info.st_mode & 0o077 or not marker.is_file() or marker.is_symlink()):
        raise RuntimeError("Identity was not created by the isolated test harness")
    path = root / "gateway.sqlite3"
    if path.is_symlink():
        raise RuntimeError("Isolated gateway database must not be a symlink")
    return sqlite3.connect(path.as_uri() + "?mode=rw", uri=True, timeout=4)


def fixture_session(root, client, terminal, role, allow_estop_reset=False):
    """Seed an isolated principal and exercise actual HTTPS refresh."""
    principal = str(uuid.uuid4())
    refresh = secrets.token_hex(32)
    digest = hashlib.sha256(refresh.encode()).hexdigest()
    with fixture_database(root) as database:
        vehicle = database.execute("SELECT value FROM config WHERE key='vehicle_id'").fetchone()[0]
        database.execute(
            "INSERT INTO pairings (principal,terminal,role,estop_reset) VALUES (?,?,?,?)",
            (principal, terminal, role, int(allow_estop_reset)),
        )
        database.execute("INSERT INTO sessions VALUES (?,?,?,?,?)",
                         (principal, secrets.token_hex(32), digest, 0, int(time.time() + 30)))
    return client.request("POST", "/session/refresh", 200,
                          dict(vehicle_id=vehicle, refresh_token=refresh))


def fixture_code(root, terminal, port, host):
    """Return the normal OPAQUE vehicle code for an externally driven fixture."""
    with fixture_database(root) as database:
        database.execute("BEGIN IMMEDIATE")
        vehicle = database.execute("SELECT value FROM config WHERE key='vehicle_id'").fetchone()[0]
        row = database.execute("SELECT value FROM config WHERE key='pair_code_v1'").fetchone()
        if row:
            code = row[0]
        else:
            alphabet = "23456789ABCDEFGHJKLMNPQRSTUVWXYZ"
            code = "".join(secrets.choice(alphabet) for _ in range(12))
            database.executemany("INSERT INTO config (key,value) VALUES (?,?)",
                                 [("pair_code_v1", code), ("pair_generation_v1", "1")])
    leaf = ssl.PEM_cert_to_DER_cert((root / "certificate.pem").read_text())
    return dict(vehicle_id=vehicle, terminal_id=terminal, address=f"https://{host}:{port}",
                pairing_code=code, scheme="opaque-v1", tls_fingerprint=hashlib.sha256(leaf).hexdigest())


def setup_identity(directory, bind):
    directory.mkdir(mode=0o700)
    os.umask(0o077)
    (directory / '.isolated-test-identity').touch(mode=0o600)
    names = ','.join('IP:' + host for host in dict.fromkeys(['127.0.0.1', bind]))
    subprocess.run(['openssl', 'req', '-x509', '-newkey', 'ec', '-pkeyopt',
                    'ec_paramgen_curve:P-256', '-nodes', '-days', '1',
                    '-subj', '/CN=Aether isolated integration', '-addext', 'subjectAltName=' + names,
                    '-keyout', str(directory / 'private-key.pem'),
                    '-out', str(directory / 'certificate.pem')],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=True)
    leaf = ssl.PEM_cert_to_DER_cert((directory / 'certificate.pem').read_text())
    return hashlib.sha256(leaf).hexdigest()


def clean_identity(directory):
    # Keep logs, task journals, fixture controls and any operator files.
    if directory.is_symlink():
        raise RuntimeError('Refusing to clean an identity directory replaced by a symlink')
    for name in ('private-key.pem', 'gateway.sqlite3', 'gateway.sqlite3-journal',
                 'gateway.sqlite3-wal', 'gateway.sqlite3-shm', 'certificate.pem',
                 'gateway.lock', '.isolated-test-identity'):
        (directory / name).unlink(missing_ok=True)


class Simulation:
    def __init__(self, node):
        self.node = node
        self.binding = MapBinding(kind=1, map_id='yard-v1', version='9', coordinate_epoch=1)
        self.localization_ready = True
        self.localization_method = ''
        self.standstill = True
        self.cancel_can_finish = False
        self.odom_enabled = True
        self.estop = False
        self.drive_enabled = True
        self.chassis = {}
        self.drive_healthy = True
        self.abort_next = False
        self.stopping = False
        self.goals = []
        self.completed = []
        self.speeds = []
        self.pubs = {
            'readiness':node.create_publisher(Readiness, '/task_executor/readiness', 10),
            'safety':node.create_publisher(DriveSafety, '/control/drive_safety', 10),
            'odom':node.create_publisher(Odometry, '/odom', 10),
            'pose':node.create_publisher(Odometry, '/state_estimation/pose', 10),
            'nav':node.create_publisher(TwistStamped, '/navigation/cmd_vel', 10),
        }
        self.subscription = node.create_subscription(TwistStamped, '/control/cmd_vel',
            lambda msg: self.speeds.append(msg.twist.linear.x), 30)
        self.action = ActionServer(node, NavigateToPose, '/navigate_to_pose', self.execute,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())
        self.timer = node.create_timer(.04, self.publish)

    def publish(self):
        stamp = self.node.get_clock().now().to_msg()
        self.pubs['readiness'].publish(Readiness(stamp=stamp, binding=self.binding,
            localization_ready=self.localization_ready, tf_ready=self.localization_ready,
            costmap_ready=True, navigation_ready=self.localization_ready,
            localization_method=self.localization_method))
        if self.drive_enabled:
            board = dict(board_feedback=True, board_online=True, state_fresh=True,
                         mode_valid=True, automatic_mode=True, standstill_valid=True,
                         remote_estop_valid=True, remote_estop=self.estop,
                         body_estop_config_known=True, chassis_fault_valid=True)
            board.update(self.chassis)
            self.pubs['safety'].publish(DriveSafety(stamp=stamp, healthy=self.drive_healthy,
                standstill=self.standstill, emergency_stop=self.estop, **board))
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.twist.twist.linear.x = .11 if self.standstill is False else 0.
        if self.odom_enabled:
            self.pubs['odom'].publish(odom)
        odom.header.frame_id = 'map'
        odom.pose.pose.orientation.w = 1.
        self.pubs['pose'].publish(odom)
        if self.goals and self.goals[-1].is_active:
            cmd = TwistStamped()
            cmd.header.stamp = stamp
            cmd.twist.linear.x = .2
            self.pubs['nav'].publish(cmd)

    def execute(self, goal):
        self.goals.append(goal)
        ticks = 0
        while rclpy.ok() and goal.is_active:
            if self.stopping:
                goal.abort()
                break
            if goal.is_cancel_requested and self.cancel_can_finish:
                goal.canceled()
                self.completed.append(goal)
                break
            if self.abort_next:
                self.abort_next = False
                goal.abort()
                return NavigateToPose.Result(error_code=999, error_msg='isolated Nav2 failure')
            ticks += 1
            feedback = NavigateToPose.Feedback()
            feedback.navigation_time.nanosec = ticks * 50000000 % 1000000000
            feedback.navigation_time.sec = ticks // 20
            feedback.distance_remaining = 1.7
            feedback.estimated_time_remaining.sec = 3
            goal.publish_feedback(feedback)
            time.sleep(.05)
        return NavigateToPose.Result()

    def locked(self):
        return self.speeds and self.speeds[-1] == 0.

    def moving(self):
        return self.speeds and abs(self.speeds[-1] - .2) < 1e-8


def test(client, identity, args, sim, gateway):
    vehicle = args.vehicle
    port = args.port
    def credential(terminal, role):
        result = fixture_session(identity, client, terminal, role)
        client.request('POST', '/pair', 404, {
            'vehicle_id': vehicle, 'terminal_id': terminal, 'pairing_code': '0' * 48,
        })
        assert result['role'] == role and result['tls_fingerprint'] == client.fingerprint
        return result

    def write(revision, **fields):
        return {'vehicle_id': vehicle, 'request_id': str(uuid.uuid4()),
                'expected_revision': revision, **fields}

    def get_state(token):
        return client.request('GET', '/state', 200, token=token)

    a_session = credential('operator-a', 'operator')
    b = credential('operator-b', 'operator')['access_token']
    observer = credential('observer', 'observer')['access_token']
    client.request('GET', '/state', 401)
    denied = get_state(observer)
    lan_client = Client(port, client.fingerprint, args.bind)
    assert lan_client.request('GET', '/state', 200, token=observer)['vehicle_id'] == vehicle
    assert client.request('POST', '/control/leases', 403,
        write(denied['control']['revision']), observer)['error']['code'] == 'FORBIDDEN'
    expected_capabilities = {'navigate_to_pose': True, 'navigate_through_poses': True, 'map_preview': False,
                             'media_profiles': [], 'estop_reset': True, 'task_resume': True,
                             'map_management': False, 'initial_pose': False, 'map_bundle_transfer': False,
                             'localization_mode_control': False, 'follow_path': False, 'fleet_view': False,
                             'fleet_continuous_follow': False, 'parameters': True}
    assert {key: denied['capabilities'][key] for key in expected_capabilities} == expected_capabilities
    refresh = {'vehicle_id': vehicle, 'refresh_token': a_session['refresh_token']}
    a = client.request('POST', '/session/refresh', 200, refresh)['access_token']
    client.request('POST', '/session/refresh', 401, refresh)
    client.request('GET', '/state', 401, token=a_session['access_token'])
    try:
        Client(port, '0' * 64).request('GET', '/state', 200, token=observer)
    except ssl.SSLError:
        pass
    else:
        raise AssertionError('Incorrect TLS fingerprint did not fail')
    print('PASS TLS pin, one-use pairing, roles and token rotation', flush=True)

    state = eventually(lambda: (s if s['pose'] and s['speed'] and
        s['health']['navigation'] == 'READY' and s['safety']['standstill_confirmed'] else None)
        if (s := get_state(observer)) else None)
    with ThreadPoolExecutor(2) as contenders:
        futures = [(token, contenders.submit(client.request, 'POST', '/control/leases',
            (201, 409), write(state['control']['revision']), token)) for token in (a, b)]
        outcomes = [(token, f.result()) for token, f in futures]
    assert sum('lease_id' in result for _, result in outcomes) == 1
    winner, initial = next((token, result) for token, result in outcomes if 'lease_id' in result)
    assert [result['error']['code'] for _, result in outcomes if 'error' in result] == ['LEASE_BUSY']
    client.request('POST', '/control/leases/' + initial['lease_id'] + '/release', 200,
        write(initial['control_revision'], lease_id=initial['lease_id'],
              lease_epoch=initial['lease_epoch']), winner)
    state = get_state(observer)
    start_cursor = state['cursor']
    acquire = write(state['control']['revision'])
    lease = client.request('POST', '/control/leases', 201, acquire, a)
    contender = write(lease['control_revision'])
    assert client.request('POST', '/control/leases', 409, contender, b)['error']['code'] == 'LEASE_BUSY'
    assert client.request('POST', '/control/leases', 201, acquire, a) == lease
    fields = {key: lease[key] for key in ('lease_id', 'lease_epoch')}
    base = '/control/leases/' + lease['lease_id']
    rev = lease['control_revision']
    with EventStream(client, observer, vehicle, start_cursor) as stream:
        record = stream.until(lambda e: e.get('replace', {}).get('control', {}).get(
            'holder_terminal_id') == 'operator-a')
        assert int(record['revision']) > int(start_cursor['revision'])
        stream.until(lambda e: e.get('type') == 'heartbeat')
        reconnect = {'epoch': record['epoch'], 'revision': record['revision']}
    renewed = client.request('POST', base + '/renew', 200, write(rev, renew_seq='1', **fields), a)
    assert renewed['control_revision'] == rev
    with EventStream(client, observer, vehicle, reconnect) as stream:
        record = stream.until(lambda e: e.get('replace', {}).get('control', {}).get(
            'expires_at') == renewed['expires_at'])
        assert int(record['revision']) > int(reconnect['revision'])
    with EventStream(client, observer, vehicle,
                     {'epoch': start_cursor['epoch'], 'revision': '99999999'}, 'resync_required'):
        pass
    release = write(rev, **fields)
    after_release = client.request('POST', base + '/release', 200, release, a)
    assert after_release['control']['holder_terminal_id'] is None
    assert client.request('POST', base + '/release', 200, release, a) == after_release
    state = get_state(observer)
    lease_b = client.request('POST', '/control/leases', 201, write(state['control']['revision']), b)
    assert int(lease_b['lease_epoch']) > int(lease['lease_epoch'])
    print('PASS snapshot, WSS heartbeat and replay/resync, lease competition and release', flush=True)

    old_fields = fields
    fields = {key: lease_b[key] for key in ('lease_id', 'lease_epoch')}
    rev = lease_b['control_revision']
    base = '/control/leases/' + lease_b['lease_id']
    state = get_state(observer)
    correct = state['localization']['binding']
    goal = {'x_m': 1.25, 'y_m': -.4, 'yaw_rad': .3}
    def navigation(revision, binding, fields):
        return write(revision, type='navigate_to_pose', binding=binding, goal=goal, **fields)
    assert client.request('POST', '/tasks', 409, navigation(rev, correct, old_fields),
                          a)['error']['code'] == 'LEASE_EXPIRED'
    wrong = dict(correct, version='wrong')
    denied = client.request('POST', '/tasks', 409, navigation(rev, wrong, fields), b)
    assert denied['error']['code'] == 'MAP_BINDING_MISMATCH'
    assert denied['error']['details']['current_binding'] == correct

    sim.binding = MapBinding(kind=1, map_id='yard-v1', version='9', coordinate_epoch=2)
    state = eventually(lambda: s if (s := get_state(observer))['control']['revision'] != rev else None)
    assert client.request('POST', '/tasks', 409, navigation(state['control']['revision'], correct, fields),
                          b)['error']['code'] == 'MAP_BINDING_MISMATCH'
    correct = state['localization']['binding']
    assert correct['coordinate_epoch'] == '2'
    assert client.request('POST', '/tasks', 409, navigation(rev, correct, fields), b)['error']['code'] == 'STALE_REVISION'
    rev = state['control']['revision']
    client.request('POST', base + '/renew', 200, write(rev, renew_seq='1', **fields), b)
    submit = navigation(rev, correct, fields)
    accepted = client.request('POST', '/tasks', 202, submit, b)
    task = accepted['task']['task_id']
    task_uri = '/tasks/' + task
    assert client.request('POST', '/tasks', 202, submit, b) == accepted
    conflict = dict(submit, goal=dict(goal, x_m=5.))
    assert client.request('POST', '/tasks', 409, conflict, b)['error']['code'] == 'ID_CONFLICT'
    eventually(sim.moving)
    sim.standstill = False
    assert len(sim.goals) == 1 and sim.goals[0].request.pose.header.frame_id == 'map'
    assert sim.goals[0].request.pose.pose.position.x == 1.25
    eventually(lambda: get_state(observer)['navigation_goal_activity'] == 'ACTIVE')
    print('PASS real executor ACTIVE reaches V1 state on the accepted Nav2 goal', flush=True)
    with EventStream(client, observer, vehicle, state['cursor']) as stream:
        run = stream.until(lambda event: event.get('task_update', {}).get('task_id') == task
                           and event['task_update'].get('feedback'))
        assert run['task_update']['status'] == 'RUNNING'
        assert run['replace']['active_task']['task_id'] == task
        assert run['task_update']['feedback']['distance_remaining_m'] > 0
        running = client.request('GET', task_uri, 200, token=observer)['task']
        client.request('POST', base + '/renew', 200, write(rev, renew_seq='2', **fields), b)
        cancel = write(running['revision'], **fields)
        out = client.request('POST', task_uri + '/cancel', 202, cancel, b)
        assert out['task']['status'] == 'CANCELING'
        assert client.request('POST', task_uri + '/cancel', 202, cancel, b) == out
        eventually(sim.locked)
        eventually(lambda: sim.goals[0].is_cancel_requested)
        assert client.request('GET', task_uri, 200, token=observer)['task']['status'] == 'CANCELING'
        sim.cancel_can_finish = True
        eventually(lambda: len(sim.completed) == 1)
        assert client.request('GET', task_uri, 200, token=observer)['task']['status'] == 'CANCELING'
        sim.standstill = True
        end = stream.until(lambda e: e.get('task_update', {}).get('status') == 'CANCELED')
        assert end['replace']['active_task'] is None
    print('PASS wrong map/stale coordinate revision, idempotent single Goal, feedback and cancel-to-standstill',
          flush=True)

    sim.odom_enabled = False
    eventually(lambda: get_state(observer)['speed'] is None)
    eventually(lambda: get_state(observer)['control']['holder_terminal_id'] is None)
    assert client.request('POST', '/tasks', 409, navigation(rev, correct, fields),
                          b)['error']['code'] == 'LEASE_EXPIRED'
    assert client.request('POST', '/tasks', 202, submit, b) == accepted
    # Change binding faster than the 200 ms pose sampler with no connected client.
    # A moved-from localization object on a coincident tick would fault the gateway.
    for epoch in range(3, 35):
        sim.binding = MapBinding(kind=1, map_id='yard-v1', version='9', coordinate_epoch=epoch)
        time.sleep(.045)
    def coherent_pose():
        snapshot = get_state(observer)
        binding = snapshot['localization']['binding']
        return (binding and binding['coordinate_epoch'] == '34' and snapshot['pose'] and
                snapshot['pose']['binding'] == binding and snapshot['health']['navigation'] == 'READY')
    eventually(coherent_pose)
    print('PASS clientless binding changes / fresh pose matches final localization scope', flush=True)
    # Reproduce the crash window after executor accepted but before gateway committed its response.
    stop(gateway[0])
    with sqlite3.connect(identity / 'gateway.sqlite3') as db:
        db.execute("UPDATE requests SET status=0, response='' WHERE id=?", (submit['request_id'],))
    gateway[0] = gateway[1]()
    wait_https(client)
    def recovered_acceptance():
        reply = client.request('POST', '/tasks', (202, 503, 504), submit, b)
        if 'error' in reply:
            assert reply['error']['code'] in ('NOT_READY', 'TIMEOUT')
            return None
        return reply
    assert eventually(recovered_acceptance) == accepted
    assert len(sim.goals) == 1
    assert get_state(observer)['cursor']['epoch'] != start_cursor['epoch']
    identity_tool = Path(get_package_prefix('aether_vehicle_gateway')) / 'lib/aether_vehicle_gateway/gateway_identity.py'
    revoke = [sys.executable, str(identity_tool), '--directory',
              str(identity), 'revoke', '--terminal', 'observer']
    subprocess.run(revoke, check=True, stdout=subprocess.DEVNULL)
    client.request('GET', '/state', 401, token=observer)
    print('PASS feedback expiration, lease expiry, crash-window read-only replay and local revocation', flush=True)


def wait_https(client, stopping=lambda: False):
    def connected():
        if stopping():
            return True
        try:
            return client.request('GET', '/state', 401)
        except OSError:
            return None
    eventually(connected, 12)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory', type=Path, required=True)
    parser.add_argument('--bind', default='127.0.0.1')
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--vehicle', default='aether-gw-check')
    parser.add_argument('--hold-after-s', type=int, default=0)
    parser.add_argument('--scenario', choices=('v1', '2b', 'fleet', 'fleet_follow', 'private_follow', 'serve', 'parameters',
                                               'lease_renew_quota', 'self_unpair', 'vision_input', 'permissions'),
                        default='v1')
    args = parser.parse_args()
    assert os.environ.get('ROS_DOMAIN_ID') in ('187', '189', '191')
    assert os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
    if args.scenario == 'serve' and args.hold_after_s <= 0:
        parser.error('Serve requires a positive --hold-after-s')

    stop_requested = False

    def request_stop(_signum, _frame):
        nonlocal stop_requested
        stop_requested = True

    with ExitStack() as cleanup:
        for sig in (signal.SIGINT, signal.SIGTERM):
            cleanup.callback(signal.signal, sig, signal.signal(sig, request_stop))
        run(args, cleanup, lambda: stop_requested)


def run(args, cleanup, stopping):
    identity = args.directory / 'identity'
    assert args.directory.is_absolute()
    args.directory.mkdir(mode=0o700)
    cleanup.callback(clean_identity, identity)
    fingerprint = setup_identity(identity, args.bind)
    client = Client(args.port, fingerprint)

    log = cleanup.enter_context((args.directory / 'process.log').open('w'))

    def launch(*arguments):
        name = arguments[0]
        env = dict(os.environ, ROS_LOG_DIR=str(args.directory / ('ros-' + name)))
        process = subprocess.Popen(['ros2', 'launch', *arguments], stdout=log,
                                   stderr=subprocess.STDOUT, env=env, start_new_session=True)
        cleanup.callback(stop, process)
        return process

    def config(name, data):
        path = args.directory / (name + '.yaml')
        path.write_text(json.dumps({name: {'ros__parameters': data}}))
        return 'params_file:=' + str(path)

    # The fixture owns process signals. ROS must not shut the context down underneath it.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    cleanup.callback(rclpy.try_shutdown)
    node = rclpy.create_node('gateway_v1_sim')
    cleanup.callback(node.destroy_node)
    sim = Simulation(node)
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    worker = cleanup.enter_context(ThreadPoolExecutor(1))
    cleanup.callback(executor.shutdown, timeout_sec=3.)
    cleanup.callback(setattr, sim, 'stopping', True)
    worker.submit(executor.spin)
    if stopping():
        return
    launch('aether_velocity_arbiter', 'velocity_arbiter.launch.py')
    task_executor = launch('aether_task_executor', 'task_executor.launch.py',
        config('aether_task_executor', {'vehicle_id': args.vehicle,
            'enable_fleet_follow':args.scenario in ('fleet_follow','private_follow'),
            'state_file': str(args.directory / 'task.cbor')}))
    params = {'vehicle_id': args.vehicle,
        'vehicle_name': 'Gateway validation', 'bind_addresses': list(dict.fromkeys(
            ['127.0.0.1', args.bind])), 'port': args.port, 'identity_directory': str(identity)}
    if args.scenario == 'private_follow':
        params.update(enable_fleet_follow=True)
    if args.scenario == 'permissions':
        params.update(enable_media_preview=True, enable_map_management=True,
                      map_root=str(args.directory / 'maps'), fleet_session_id='permissions',
                      fleet_view_publisher='role-a')
    if args.scenario in ('fleet','fleet_follow'):
        params.update(fleet_session_id='test-fleet',fleet_view_publisher='fleet-publisher',
                      fleet_view_readers=['radio-reader'],enable_fleet_follow=args.scenario=='fleet_follow')
    gateway_config = config('aether_vehicle_gateway', params)

    def start_gateway():
        return launch('aether_vehicle_gateway', 'gateway.launch.py', gateway_config)

    gateway = [start_gateway(), start_gateway]
    wait_https(client, stopping)
    if stopping():
        return
    print('READY for independent LAN discovery', flush=True)
    if args.scenario == '2b':
        from estop_2b import exercise
        exercise(client, identity, args, sim, fixture_session)
    elif args.scenario == 'fleet':
        from fleet_view import exercise
        exercise(client, identity, args, sim, fixture_session, gateway)
    elif args.scenario in ('fleet_follow','private_follow'):
        from fleet_follow_gateway import exercise
        exercise(client,identity,args,sim,fixture_session,gateway)
    elif args.scenario == 'parameters':
        from parameters import exercise
        launch('date_adapter', 'date_adapter.launch.py', 'enable_imu:=false')
        exercise(client, identity, args, node, fixture_session, task_executor, executor)
    elif args.scenario == 'v1':
        test(client, identity, args, sim, gateway)
    elif args.scenario == 'lease_renew_quota':
        from lease_renew_quota import exercise
        exercise(client, identity, args, sim, gateway)
    elif args.scenario == 'vision_input':
        from vision_input import exercise
        exercise(client, identity, args, node, fixture_session)
    elif args.scenario == 'self_unpair':
        from self_unpair import exercise
        exercise(client, identity, args, node, gateway)
    elif args.scenario == 'permissions':
        from session_permissions import exercise
        exercise(client, identity, args.vehicle, node)
    else:
        sim.cancel_can_finish = True

    deadline = time.monotonic() + args.hold_after_s
    controls = args.directory / 'fixture-controls.json'
    while not stopping() and time.monotonic() < deadline:
        if args.scenario == 'serve' and controls.is_file():
            try:
                settings = json.loads(controls.read_text())
                for name in ('estop', 'standstill', 'drive_enabled', 'cancel_can_finish'):
                    if type(settings.get(name)) is bool:
                        setattr(sim, name, settings[name])
            except (ValueError, OSError, AttributeError):
                pass
        time.sleep(.1)


if __name__ == '__main__':
    main()
