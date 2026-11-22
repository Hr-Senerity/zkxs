"""Exercise P1 through a PTY, real ROS nodes and the V1 TLS endpoint."""

import argparse
import binascii
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
import errno
import json
import os
from pathlib import Path
import pty
import signal
import struct
import subprocess
import threading
import time
import tty
import uuid

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from tf2_msgs.msg import TFMessage

from client import Client
from live_gateway import clean_identity, eventually, provision, setup_identity, stop, wait_https
from motion_extensions import MotionFixture

MODEL = 0x5a4b0001  # Test-only model and dimensions.
RADIUS = .035
TRACK = .20


def frame(kind, sequence, body):
    packet = struct.pack('<BBH', 1, kind, sequence) + body
    return b'\xa5\x5a' + packet + struct.pack('<H', binascii.crc_hqx(packet, 0xffff))


class Board:
    def __init__(self, directory):
        self.path = directory / 'serial'
        self.master = self.slave = None
        self.open()
        self.model = MODEL
        self.boot = 7
        self.sequence = 0
        self.heartbeat_sequence = 0
        self.state_enabled = True
        self.heartbeat_enabled = True
        self.pending_heartbeat = True
        self.safety = 4
        self.valid = 7
        self.left = self.right = 0.
        self.skip = False
        self.step = False
        self.requested_state = None
        self.transmitted = []
        self.commands = []
        self.failure = None
        self.buffer = bytearray()
        self.shutdown = threading.Event()
        self.lock = threading.Lock()
        self.worker = threading.Thread(target=self.run, daemon=True)
        self.worker.start()

    def open(self):
        self.master, self.slave = pty.openpty()
        tty.setraw(self.slave)
        os.set_blocking(self.master, False)
        target = self.path.with_suffix('.new')
        target.symlink_to(os.ttyname(self.slave))
        target.replace(self.path)

    def unplug(self):
        with self.lock:
            os.close(self.master)
            os.close(self.slave)
            self.master = self.slave = None
            self.path.unlink()

    def reconnect(self):
        with self.lock:
            self.open()
            self.pending_heartbeat = True
            self.buffer.clear()

    def close(self):
        self.shutdown.set()
        self.worker.join(timeout=3)
        if self.master is not None:
            os.close(self.master)
            os.close(self.slave)
        self.path.unlink(missing_ok=True)
        if self.failure:
            raise self.failure

    def run(self):
        try:
            self.loop()
        except Exception as error:
            self.failure = error

    def loop(self):
        heartbeat_at = 0.
        while not self.shutdown.wait(.01):
            with self.lock:
                if self.master is None:
                    continue
                instant = time.monotonic()
                if self.heartbeat_enabled and (instant >= heartbeat_at or self.pending_heartbeat):
                    body = struct.pack('<II', self.boot, self.model)
                    self.emit(frame(0x23, self.heartbeat_sequence, body))
                    self.heartbeat_sequence = (self.heartbeat_sequence + 1) % 65536
                    heartbeat_at = instant + 1.
                    self.pending_heartbeat = False
                if self.state_enabled or self.requested_state is not None:
                    if self.skip:
                        self.sequence = (self.sequence + 1) % 65536
                        self.skip = False
                    if self.requested_state is not None:
                        self.sequence = self.requested_state
                        self.requested_state = None
                    values = (self.left, self.right, 128, -64, 5460, 66, -131, 328,
                              0x1ff, self.safety, self.valid, 24000, 500, -520, 38, 40, 0, 0x7f)
                    self.emit(frame(0x22, self.sequence, struct.pack('<ff6hHBBHhhBBBB', *values)))
                    self.transmitted.append((self.sequence, instant))
                    self.sequence = (self.sequence + 1) % 65536
                    if self.step:
                        self.state_enabled = False
                self.read_commands(instant)

    def emit(self, data):
        try:
            os.write(self.master, data)
        except BlockingIOError:
            # The driver may briefly leave the PTY unopened while it reconnects.
            pass

    def read_commands(self, instant):
        try:
            self.buffer.extend(os.read(self.master, 1024))
        except OSError as error:
            if error.errno not in (errno.EAGAIN, errno.EIO):
                raise
        while len(self.buffer) >= 16:
            data = self.buffer[:16]
            if data[:4] != b'\xa5\x5a\x01\x21' or (
                    binascii.crc_hqx(data[2:-2], 0xffff) != int.from_bytes(data[-2:], 'little')):
                del self.buffer[0]
                continue
            del self.buffer[:16]
            seq, v, yaw = struct.unpack('<Hff', data[4:-2])
            self.commands.append((instant, seq, v, yaw))


class Fixture(MotionFixture):
    def __init__(self, node):
        super().__init__(node)
        self.drive_enabled = self.odom_enabled = False
        self.sensors.cancel()  # The track driver owns the dynamic base_link transform.
        self.odometry = {}
        self.transforms = {}
        self.odom_sub = node.create_subscription(Odometry, '/odom', self.record_odom, 30)
        self.tf_sub = node.create_subscription(TFMessage, '/tf', self.record_tf, 30)

    @staticmethod
    def stamp(message):
        return message.header.stamp.sec, message.header.stamp.nanosec

    def record_odom(self, message):
        self.odometry[self.stamp(message)] = message

    def record_tf(self, message):
        for transform in message.transforms:
            if transform.header.frame_id == 'odom' and transform.child_frame_id == 'base_link':
                self.transforms[self.stamp(transform)] = transform

    def publish(self):
        super().publish()
        if self.through_goals and self.through_active:
            cmd = TwistStamped()
            cmd.header.stamp = self.node.get_clock().now().to_msg()
            cmd.twist.linear.x = .2
            self.pubs['nav'].publish(cmd)

    through_active = False

    def execute_through(self, goal):
        self.through_active = True
        try:
            return super().execute_through(goal)
        finally:
            self.through_active = False


def board_motion(board, after):
    return any(t >= after and v > .19 for t, _, v, _ in board.commands)


def exercise(client, root, args, sim, board):
    def pair(terminal, reset):
        ticket = provision(root / 'identity', terminal, 'operator', args.port, reset)
        return client.request('POST', '/pair', 200, {
            key: ticket[key] for key in ('vehicle_id', 'terminal_id', 'pairing_code')
        })['access_token']

    privileged = pair('p1-harness', True)
    token = pair('p1-stop-only', False)

    def state():
        return client.request('GET', '/state', 200, token=token)

    def safe(test):
        return eventually(lambda: data if test(data := state()['safety']) else None)

    def write(path, status, revision, **fields):
        body = dict(vehicle_id=args.vehicle, request_id=str(uuid.uuid4()),
                    expected_revision=revision, **fields)
        return client.request('POST', path, status, body, token)

    settling = safe(lambda data: data['drive_mode'] == 'AUTO' and data['standstill_confirmed'])
    assert settling['chassis_estop_active'] is False
    assert settling['body_estop_configured'] is True
    plain = write('/control/leases', 201, state()['control']['revision'])
    plain_fields = {key: plain[key] for key in ('lease_id', 'lease_epoch')}
    body = dict(vehicle_id=args.vehicle, request_id=str(uuid.uuid4()),
                expected_revision=state()['safety']['revision'], active=True, **plain_fields)
    receipt = client.request('POST', '/safety/estop/soft', 200, body, token)
    assert receipt['safety']['app_soft_estop_active'] is True
    assert client.request('POST', '/safety/estop/soft', 200, body, token) == receipt
    denied = write('/safety/estop/soft', 403, state()['safety']['revision'],
                   active=False, **plain_fields)
    assert denied['error']['code'] == 'FORBIDDEN'
    write('/control/leases/' + plain['lease_id'] + '/release', 200,
          state()['control']['revision'], **plain_fields)
    token = privileged
    lease = write('/control/leases', 201, state()['control']['revision'])
    fields = {key: lease[key] for key in ('lease_id', 'lease_epoch')}
    write('/safety/estop/soft', 200, state()['safety']['revision'], active=False, **fields)
    write('/safety/estop/reset', 200, state()['safety']['revision'], **fields)
    print('PASS soft-stop permissions, independent release/reset and idempotent receipt', flush=True)

    def renew():
        write('/control/leases/' + lease['lease_id'] + '/renew', 200,
              state()['control']['revision'], **fields)

    def soft(active):
        renew()
        return write('/safety/estop/soft', 200, state()['safety']['revision'],
                     active=active, **fields)['safety']

    def get_task():
        return client.request('GET', path, 200, token=token)['task']

    def task_is(test):
        return eventually(lambda: task if test(task := get_task()) else None)

    def action(name, code=202):
        renew()
        return write(path + '/' + name, code, get_task()['revision'], **fields)

    def submit(points):
        snapshot = state()
        kind = 'navigate_to_pose' if len(points) == 1 else 'navigate_through_poses'
        goals = {'goal': points[0]} if len(points) == 1 else {'goals': points}
        return write('/tasks', 202, snapshot['control']['revision'],
                     binding=snapshot['localization']['binding'], type=kind, **goals, **fields)['task']

    def pose_is(linear, yaw):
        def match():
            samples = sorted(set(sim.odometry.copy()) & set(sim.transforms.copy()))
            if not samples:
                return None
            latest = samples[-1]
            odom = sim.odometry[latest]
            transform = sim.transforms[latest]
            assert odom.pose.pose.orientation == transform.transform.rotation
            assert odom.pose.pose.position.x == transform.transform.translation.x
            twist = odom.twist.twist
            return odom if abs(twist.linear.x - linear) < 1e-6 and abs(twist.angular.z - yaw) < 1e-6 else None
        return eventually(match)

    for left, right, linear, yaw in [(1., 1., RADIUS, 0.), (-1., -1., -RADIUS, 0.),
                                     (-1., 1., 0., 2 * RADIUS / TRACK)]:
        with board.lock:
            board.left, board.right = left, right
        pose_is(linear, yaw)
    print('PASS serial differential forward, reverse, left turn and identical odom/TF stamp', flush=True)

    def step(sequence):
        count = len(sim.odometry)
        with board.lock:
            board.requested_state = sequence
        until = time.monotonic() + .08
        while len(sim.odometry) == count and time.monotonic() < until:
            time.sleep(.002)
        assert len(sim.odometry) > count, f'No odometry for isolated STATE {sequence}'
        return sim.odometry[max(sim.odometry)]

    with board.lock:
        board.step = True
        board.state_enabled = False
        board.left = board.right = 1.
        next_seq = board.sequence
    time.sleep(.03)
    # First pair is contiguous and must integrate; the next deliberately skips one STATE.
    a = step(next_seq)
    b = step((next_seq + 1) % 65536)
    c = step((next_seq + 3) % 65536)
    assert b.pose.pose.position != a.pose.pose.position
    assert c.pose.pose.position == b.pose.pose.position
    time.sleep(.14)
    d = step((next_seq + 40000) % 65536)
    assert d.pose.pose.position == c.pose.pose.position
    with board.lock:
        board.left = board.right = 0.
        board.step = False
        board.state_enabled = True
    print('PASS dropped STATE and 100 ms outage with sequence jump both rebuild integral base', flush=True)

    safe(lambda info: info['standstill_confirmed'] is True)
    points = [{'x_m': x, 'y_m': 0., 'yaw_rad': 0.} for x in (.5, 1.)]
    initial = submit(points[:1])
    path = '/tasks/' + initial['task_id']
    eventually(lambda: board_motion(board, 0))
    asserted = soft(True)
    assert asserted['app_soft_estop_active'] is True and asserted['chassis_estop_active'] is False
    waiting = task_is(lambda task: task['status'] == 'WAIT_ESTOP')
    assert not waiting['resume_allowed'] and len(sim.goals) == 1
    safe(lambda info: info['velocity_source'] == 'NONE')
    cut = time.monotonic()
    time.sleep(.15)
    assert not board_motion(board, cut)
    released = soft(False)
    assert released['app_soft_estop_active'] is False and released['estop_latched'] is True
    continued = action('continue')['task']
    assert continued['status'] == 'RUNNING' and continued['execution_epoch'] == initial['execution_epoch']
    eventually(lambda: board_motion(board, cut))
    assert len(sim.goals) == 1
    action('cancel')
    task_is(lambda task: task['status'] == 'CANCELED')
    print('PASS V1 soft stop, lock zero and continued the identical single-point action', flush=True)

    renew()
    multi = submit(points)
    path = '/tasks/' + multi['task_id']
    task_is(lambda task: (task.get('feedback') or {}).get('remaining_poses') == 1)
    assert soft(True)['app_soft_estop_active']
    task_is(lambda task: task['status'] == 'WAIT_ESTOP')
    time.sleep(.15)
    assert soft(False)['app_soft_estop_active'] is False
    assert action('continue')['task']['execution_epoch'] == multi['execution_epoch']
    assert len(sim.through_goals) == 1
    board.safety = 5
    safe(lambda info: info['remote_estop_active'] is True)
    task_is(lambda task: task['status'] == 'WAIT_ESTOP')
    assert soft(True)['chassis_estop_active'] is True
    board.safety = 7
    safe(lambda info: info['body_estop_active'] is True)
    board.safety = 6
    safe(lambda info: info['remote_estop_active'] is False and info['chassis_estop_active'] is True)
    assert soft(False)['chassis_estop_active'] is True
    # The task timer expires without any operator request or renewal.
    time.sleep(3.15)
    board.safety = 4
    safe(lambda info: info['chassis_estop_active'] is False)
    lease = write('/control/leases', 201, state()['control']['revision'])
    fields = {key: lease[key] for key in ('lease_id', 'lease_epoch')}
    assert action('continue', 409)['error']['code'] == 'ESTOP_CONTINUE_EXPIRED'
    write('/safety/estop/reset', 200, state()['safety']['revision'], **fields)
    task_is(lambda task: task['resume_allowed'])
    resumed = action('resume')['task']
    assert resumed['execution_epoch'] != multi['execution_epoch']
    eventually(lambda: len(sim.through_goals) == 2)
    remaining = sim.through_goals[-1].poses
    assert [pose.pose.position.x for pose in remaining] == [points[-1]['x_m']]
    action('cancel')
    task_is(lambda task: task['status'] == 'CANCELED')
    print('PASS independent remote/body/App sources, local 3 s timeout, explicit remaining-point resume', flush=True)

    renew()
    third = submit(points[:1])
    path = '/tasks/' + third['task_id']
    moving_since = time.monotonic()
    eventually(lambda: board_motion(board, moving_since))
    with board.lock:
        board.state_enabled = False
    safe(lambda info: not info['drive_feedback_fresh'])
    after_outage = time.monotonic()
    with board.lock:
        board.sequence = (board.sequence + 40000) % 65536
        board.state_enabled = True
    safe(lambda info: info['drive_mode'] == 'AUTO')
    task_is(lambda task: task['status'] == 'FAILED')
    assert not board_motion(board, after_outage)
    print('PASS STATE outage revokes the active grant and fresh serial samples cannot reuse it', flush=True)

    renew()
    manual_test = submit(points[:1])
    path = '/tasks/' + manual_test['task_id']
    flowing = time.monotonic()
    eventually(lambda: board_motion(board, flowing))
    with board.lock:
        board.safety = 0
        board.left = board.right = 1.
    safe(lambda info: info['drive_mode'] == 'MANUAL')
    cutoff = time.monotonic()
    time.sleep(.2)
    assert get_task()['status'] != 'FAILED'  # Wheel feedback has not confirmed standstill.
    assert not board_motion(board, cutoff)
    with board.lock:
        board.left = board.right = 0.
    task_is(lambda task: task['status'] == 'FAILED')
    renew()
    snapshot = state()
    denial = write('/tasks', 503, snapshot['control']['revision'],
                   type='navigate_to_pose', goal=points[0], binding=snapshot['localization']['binding'],
                   **fields)
    assert denial['error']['code'] == 'NOT_READY'
    print('PASS sustained manual takeover: no NX command, terminal only after wheel stop, no new Goal',
          flush=True)
    assert soft(True)['app_soft_estop_active'] is True
    assert soft(False)['drive_mode'] == 'MANUAL'
    board.safety = 4
    safe(lambda info: info['drive_mode'] == 'AUTO')
    with board.lock:
        board.valid = 6
    safe(lambda info: info['remote_estop_active'] is None and info['chassis_estop_active'] is None)
    with board.lock:
        board.valid = 7
        board.model = MODEL + 1
        board.pending_heartbeat = True
    safe(lambda info: info['drive_mode'] is None)
    with board.lock:
        board.model = MODEL
        board.boot += 1
        board.pending_heartbeat = True
    safe(lambda info: info['drive_mode'] == 'AUTO')
    board.unplug()
    safe(lambda info: info['drive_mode'] is None)
    board.reconnect()
    safe(lambda info: info['drive_mode'] == 'AUTO')
    with board.lock:
        board.heartbeat_enabled = False
    safe(lambda info: info['drive_mode'] is None)
    with board.lock:
        board.heartbeat_enabled = True
        board.pending_heartbeat = True
    safe(lambda info: info['drive_mode'] == 'AUTO')
    print('PASS manual mode, invalid source, wrong model, restart, reconnect and independent heartbeat timeout',
          flush=True)


def run(args, cleanup, stopping):
    root = args.directory
    root.mkdir(mode=0o700)
    identity = root / 'identity'
    cleanup.callback(clean_identity, identity)
    fingerprint = setup_identity(identity, args.bind)
    (root / 'fingerprint').write_text(fingerprint)
    client = Client(args.port, fingerprint)
    board = Board(root)
    cleanup.callback(board.close)
    log = cleanup.enter_context((root / 'process.log').open('w'))

    def launch(package, name, parameters=None, key='params_file', node_name=None):
        options = []
        if parameters is not None:
            config = root / (package + '.yaml')
            config.write_text(json.dumps({node_name or package: {'ros__parameters': parameters}}))
            options = [key + ':=' + str(config)]
        proc = subprocess.Popen(['ros2', 'launch', package, name + '.launch.py', *options],
                                stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                                env=dict(os.environ, ROS_LOG_DIR=str(root / ('ros-' + name))))
        cleanup.callback(stop, proc)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    cleanup.callback(rclpy.try_shutdown)
    node = rclpy.create_node('track_p1_fixture')
    cleanup.callback(node.destroy_node)
    sim = Fixture(node)
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    worker = cleanup.enter_context(ThreadPoolExecutor(1))
    cleanup.callback(executor.shutdown, timeout_sec=4.)
    cleanup.callback(setattr, sim, 'stopping', True)
    worker.submit(executor.spin)
    launch('track_sdk', 'track_sdk', {
        'serial_device': str(board.path), 'model_code': MODEL,
        'wheel_radius_m': RADIUS, 'wheel_track_m': TRACK, 'body_estop_configured': 1,
        'accel_lsb_per_g': 5460., 'gyro_lsb_per_deg_s': 65.536, 'imu_frame': 'fixture_imu'
    }, key='config')
    launch('zkxs_velocity_arbiter', 'velocity_arbiter')
    launch('zkxs_task_executor', 'task_executor', {
        'vehicle_id': args.vehicle, 'state_file': str(root / 'task.cbor')})
    launch('zkxs_vehicle_gateway', 'gateway', {
        'vehicle_id': args.vehicle, 'vehicle_name': 'P1 isolated track',
        'bind_addresses': list(dict.fromkeys(['127.0.0.1', args.bind])),
        'port': args.port, 'identity_directory': str(identity)})
    wait_https(client, stopping)
    if not args.terminal:
        exercise(client, root, args, sim, board)
        return
    eventually(lambda: bool(sim.odometry))
    ticket = provision(identity, args.terminal, 'operator', args.port, True, args.bind)
    ticket_file = root / 'windows-pairing.json'
    ticket_file.write_text(json.dumps(ticket))
    cleanup.callback(ticket_file.unlink, missing_ok=True)
    print('READY', args.vehicle, f'https://{args.bind}:{args.port}', ticket_file, flush=True)
    while not stopping():
        board.safety = 4 | (1 if (root / 'remote-estop').exists() else 0) | (
            2 if (root / 'body-estop').exists() else 0)
        time.sleep(.02)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory', type=Path, required=True)
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--bind', default='127.0.0.1')
    parser.add_argument('--vehicle', default='zkxs-track-p1')
    parser.add_argument('--terminal', help='Serve a dedicated Windows fixture until explicitly stopped')
    args = parser.parse_args()
    assert args.directory.is_absolute()
    assert os.environ.get('ROS_DOMAIN_ID') in ('203', '204')
    assert os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
    halted = threading.Event()
    with ExitStack() as cleanup:
        for sig in (signal.SIGINT, signal.SIGTERM):
            cleanup.callback(signal.signal, sig, signal.signal(sig, lambda *_: halted.set()))
        run(args, cleanup, halted.is_set)


if __name__ == '__main__':
    main()
