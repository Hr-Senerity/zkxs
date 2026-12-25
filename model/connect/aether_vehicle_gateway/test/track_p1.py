"""Exercise P1 through a PTY, real ROS nodes and the V1 TLS endpoint."""

import itertools
import argparse
import binascii
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from collections import deque
import errno
import json
import os
from pathlib import Path
import pty
import signal
import socketserver
import struct
import subprocess
import threading
import time
import tty
import uuid

import rclpy
from geometry_msgs.msg import TwistStamped
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from tf2_msgs.msg import TFMessage
from aether_task_executor.msg import MapBinding, TaskView
from aether_velocity_arbiter.msg import ArbiterStatus, DriveSafety

from client import Client, EventStream
from live_gateway import clean_identity, eventually, fixture_code, fixture_session, setup_identity, stop, wait_https
from motion_extensions import MotionFixture

MODEL = 0x5a4b0001  # Track matching code with test-only dimensions.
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
        self.fault_state = 0
        self.fault_valid = 0x7f
        self.left = self.right = 0.
        self.skip = False
        self.burst_next = False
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
                              0x1ff, self.safety, self.valid, 24000, 500, -520, 38, 40,
                              self.fault_state, self.fault_valid)
                    payload = struct.pack('<ff6hHBBHhhBBBB', *values)
                    batch = bytearray()
                    for _ in range(2 if self.burst_next else 1):
                        batch.extend(frame(0x22, self.sequence, payload))
                        self.transmitted.append((self.sequence, instant))
                        self.sequence = (self.sequence + 1) % 65536
                    self.emit(batch)
                    self.burst_next = False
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


class CrossHostFixture(Fixture):
    def __init__(self, node, root, board):
        self.trace_lock = threading.RLock()
        self.goal_records = {}
        self.latest = {}
        self.abort = set()
        self.board = board
        self.log_path = root / 'events.jsonl'
        self.events = deque(maxlen=80)
        self.origin = time.monotonic()
        super().__init__(node)
        sources = [
            (ArbiterStatus, '/control/arbiter_status', 'arbiter', (
                'state', 'source', 'lease_epoch', 'estop_latched', 'estop_active', 'estop_generation',
                'app_soft_estop_active', 'standstill_confirmed', 'health_fresh', 'reason')),
            (DriveSafety, '/control/drive_safety', 'drive', (
                'state_fresh', 'board_online', 'healthy', 'mode_valid', 'automatic_mode',
                'remote_estop_valid', 'remote_estop', 'body_estop_valid', 'body_estop', 'standstill')),
        ]
        for message, topic, label, fields in sources:
            node.create_subscription(message, topic, lambda item, kind=label, keys=fields:
                                     self.record(kind, {key: getattr(item, key) for key in keys}), 10)
        node.create_subscription(TaskView, '/task_executor/view', self.record_task, 40)
        node.create_subscription(TwistStamped, '/control/cmd_vel', self.record_velocity, 10)

    def elapsed_ms(self, instant=None):
        return round(1000 * ((time.monotonic() if instant is None else instant) - self.origin), 3)

    def event(self, kind, **details):
        record = dict(t_ms=self.elapsed_ms(), kind=kind, **details)
        with self.trace_lock:
            self.events.append(record)
            with self.log_path.open('a', encoding='utf-8') as stream:
                stream.write(json.dumps(record, separators=(',', ':')) + '\n')
        return record

    def record(self, kind, values):
        with self.trace_lock:
            if self.latest.get(kind) != values:
                self.latest[kind] = values
                self.event(kind, **values)

    def record_velocity(self, message):
        self.record('nx_velocity', {'linear_x': message.twist.linear.x,
                                    'angular_z': message.twist.angular.z})

    def record_task(self, view):
        task = view.task
        self.record('task', dict(task_id=task.task_id, status=task.status, revision=task.revision,
                                 execution_epoch=task.execution_epoch, reason=task.reason,
                                 next_goal_index=task.next_goal_index, remaining=task.remaining_poses,
                                 resume_allowed=view.resume_allowed))

    def execute(self, goal):
        with self.trace_lock:
            self.goals.append(goal)
        return self.execute_action(goal, NavigateToPose, [goal.request.pose])

    def execute_through(self, goal):
        with self.trace_lock:
            self.through_goals.append(goal.request)
            self.through_active = True
        try:
            return self.execute_action(goal, NavigateThroughPoses, goal.request.poses)
        finally:
            self.through_active = False

    def execute_action(self, goal, action, poses):
        goal_id = bytes(goal.goal_id.uuid).hex()
        multi = action is NavigateThroughPoses
        points = [[pose.pose.position.x, pose.pose.position.y] for pose in poses]
        with self.trace_lock:
            self.goal_records[goal_id] = dict(uuid=goal_id, type='through' if multi else 'single',
                                             points=points, remaining=len(points), active=True)
            self.event('goal_start', uuid=goal_id, type='through' if multi else 'single', points=points)
        result = action.Result()
        started = time.monotonic()
        reason = 'fixture_shutdown'
        try:
            while rclpy.ok() and not self.stopping and goal.is_active:
                if goal.is_cancel_requested:
                    goal.canceled()
                    reason = 'canceled'
                    return result
                with self.trace_lock:
                    abort = goal_id in self.abort
                    remaining = self.goal_records[goal_id]['remaining']
                if abort:
                    goal.abort()
                    reason = 'injected_abort'
                    result.error_code = 999
                    result.error_msg = 'P1-7 simulated terminal result'
                    return result
                feedback = action.Feedback(distance_remaining=1.)
                delta = int((time.monotonic() - started) * 1e9)
                feedback.navigation_time.sec, feedback.navigation_time.nanosec = divmod(delta, 10**9)
                if multi:
                    feedback.number_of_poses_remaining = remaining
                goal.publish_feedback(feedback)
                time.sleep(.03)
            if goal.is_active:
                goal.abort()
            return result
        finally:
            with self.trace_lock:
                self.goal_records[goal_id].update(active=False, terminal=reason)
                self.abort.discard(goal_id)
                self.event('goal_end', uuid=goal_id, terminal=reason)

    def set_inputs(self, controls):
        with self.board.lock:
            for key, bit in [('remote', 1), ('body', 2)]:
                if controls.get(key) == 'on':
                    self.board.safety |= bit
                elif controls.get(key) == 'off':
                    self.board.safety &= ~bit
            if controls.get('state') is not None:
                self.board.state_enabled = controls['state'] == 'on'
            values = self.read_inputs()
        return self.event('fixture_inputs', **values)

    def read_inputs(self):
        return dict(remote=bool(self.board.safety & 1), body=bool(self.board.safety & 2),
                    state=self.board.state_enabled)

    def operate(self, data):
        action = data.get('command')
        if action == 'set':
            if any(data.get(key) not in (None, 'on', 'off') for key in ('remote', 'body', 'state')):
                raise ValueError('Expected on or off')
            duration = data.get('pulse_ms')
            if duration is not None and (type(duration) is not int or not 100 <= duration <= 2000 or
                                         data.get('remote') != 'on'):
                raise ValueError('Remote pulse requires --remote on and 100–2000 ms')
            first = self.set_inputs(data)
            if duration is None:
                return {'applied': first}
            time.sleep(duration / 1000)
            return {'applied': first, 'released': self.set_inputs({'remote': 'off'})}
        if action == 'goal':
            with self.trace_lock:
                record = self.goal_records.get(data.get('uuid'))
                if not record or not record['active']:
                    raise ValueError('Goal UUID is not active')
                remaining = data.get('remaining')
                if data.get('abort') is True:
                    self.abort.add(record['uuid'])
                    return self.event('inject_abort', uuid=record['uuid'])
                if (record['type'] != 'through' or type(remaining) is not int or
                        not 1 <= remaining <= record['remaining']):
                    raise ValueError('Remaining must decrease within the active through Goal')
                record['remaining'] = remaining
                return self.event('inject_progress', uuid=record['uuid'], remaining=remaining)
        if action != 'snapshot':
            raise ValueError('Unknown fixture operation')
        with self.trace_lock, self.board.lock:
            commands = self.board.commands
            nonzero = [item for item in commands if item[2] or item[3]]
            return dict(t_ms=self.elapsed_ms(), inputs=self.read_inputs(), **self.latest,
                        goal_count=len(self.goal_records),
                        goals=[dict(item) for item in self.goal_records.values()],
                        serial=dict(commands=len(commands), nonzero=len(nonzero),
                                    last_nonzero_ms=self.elapsed_ms(nonzero[-1][0]) if nonzero else None,
                                    last_command=list(commands[-1][1:]) if commands else None),
                        events=list(self.events))


class StatusFixture(CrossHostFixture):
    def __init__(self, node, root, board):
        super().__init__(node, root, board)
        self.localization_method = 'SLAM'

    def operate(self, data):
        if data.get('command') != 'status':
            return super().operate(data)
        chassis, mode, localization = (data.get(key) for key in ('chassis', 'mode', 'localization'))
        if (chassis not in (None, 'online', 'fault', 'unknown') or
                mode not in (None, 'manual', 'auto', 'unknown') or
                localization not in (None, 'mapless', 'slam', 'unknown', 'stale')):
            raise ValueError('Invalid status test input')
        with self.board.lock:
            if chassis is not None:
                self.board.fault_state = 0 if chassis == 'online' else 1
                self.board.fault_valid = 0 if chassis == 'unknown' else 0x7f
            if mode is not None:
                self.board.valid = (self.board.valid | 4) if mode != 'unknown' else (self.board.valid & ~4)
                self.board.safety = (self.board.safety | 4) if mode == 'auto' else (self.board.safety & ~4)
        if localization is not None:
            self.localization_ready = localization != 'stale'
            self.localization_method = {'mapless': 'MAPLESS', 'slam': 'SLAM'}.get(localization, '')
            epoch = self.binding.coordinate_epoch + 1
            if localization == 'mapless':
                self.binding = MapBinding(kind=2, localization_session_id='test-live-session',
                                          coordinate_epoch=epoch)
            elif localization == 'slam':
                self.binding = MapBinding(kind=1, map_id='yard-v1', version='9', coordinate_epoch=epoch)
        return self.event('fixture_status', chassis=chassis, mode=mode, localization=localization)


class FixtureControl(socketserver.StreamRequestHandler):
    def handle(self):
        self.request.settimeout(2.)
        try:
            line = self.rfile.readline(4096)
            data = json.loads(line)
            if not isinstance(data, dict):
                raise ValueError('Expected a command object')
            reply = self.server.fixture.operate(data)
        except (ValueError, TimeoutError) as error:
            reply = {'error': str(error)}
        try:
            self.wfile.write(json.dumps(reply, separators=(',', ':')).encode() + b'\n')
        except (BrokenPipeError, ConnectionResetError):
            pass


def board_motion(board, after):
    return any(t >= after and v > .19 for t, _, v, _ in board.commands)


def exercise(client, root, args, sim, board):
    token = fixture_session(root / 'identity', client, 'p1-harness', 'operator')['access_token']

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
    safe(lambda data: data['arbiter_standstill_confirmed'] is True)
    baseline = state()
    with EventStream(client, token, args.vehicle, baseline['cursor']) as events:
        try:
            # Change only the isolated PTY wheel feedback. No lease or motion command.
            with board.lock:
                board.left = board.right = 1.
            event = events.until(lambda e: e.get('replace', {}).get('safety', {}).get(
                'arbiter_standstill_confirmed') is False)
            moving = event['replace']['safety']
            assert int(moving['revision']) > int(baseline['safety']['revision'])
            safe(lambda data: data['standstill_confirmed'] is False and
                 data['arbiter_standstill_confirmed'] is False)
        finally:
            with board.lock:
                board.left = board.right = 0.
        event = events.until(lambda e: e.get('replace', {}).get('safety', {}).get(
            'arbiter_standstill_confirmed') is True)
        assert int(event['replace']['safety']['revision']) > int(moving['revision'])
    safe(lambda data: data['standstill_confirmed'] is True and
         data['arbiter_standstill_confirmed'] is True)
    print('PASS SDK and arbiter standstill snapshot, WSS and safety revision', flush=True)
    from std_msgs.msg import Float32
    quality = sim.node.create_publisher(Float32, '/lidar_odometry/pose_quality', 1)
    sim.localization_method = 'SLAM'
    eventually(lambda: state()['localization']['method'] == 'SLAM')
    eventually(lambda: quality.get_subscription_count() > 0)
    def match(value):
        quality.publish(Float32(data=value))
        return state()['localization']['confidence'] == value
    assert state()['localization']['confidence'] is None
    eventually(lambda: match(0.0))
    eventually(lambda: match(.75))
    sim.binding.coordinate_epoch += 1
    eventually(lambda: state()['localization']['confidence'] is None)
    eventually(lambda: match(.5))
    quality.publish(Float32(data=1.25))
    eventually(lambda: state()['localization']['confidence'] is None)
    eventually(lambda: match(.25))
    time.sleep(.65)
    assert state()['localization']['confidence'] is None
    sim.localization_method = 'RTK'
    eventually(lambda: state()['localization']['method'] == 'RTK')
    quality.publish(Float32(data=.5))
    time.sleep(.3)
    assert state()['localization']['confidence'] is None
    sim.localization_method = 'SLAM'
    print('PASS confidence zero/value, binding change, invalid, expiry, non-MOLA', flush=True)
    plain = write('/control/leases', 201, state()['control']['revision'])
    plain_fields = {key: plain[key] for key in ('lease_id', 'lease_epoch')}
    body = dict(vehicle_id=args.vehicle, request_id=str(uuid.uuid4()),
                expected_revision=state()['safety']['revision'], active=True, **plain_fields)
    receipt = client.request('POST', '/safety/estop/soft', 200, body, token)
    assert receipt['safety']['app_soft_estop_active'] is True
    assert client.request('POST', '/safety/estop/soft', 200, body, token) == receipt
    write('/control/leases/' + plain['lease_id'] + '/release', 200,
          state()['control']['revision'], **plain_fields)
    for active in (True, False):
        denied = write('/safety/estop/soft', 409, state()['safety']['revision'],
                       active=active, **plain_fields)
        assert denied['error']['code'] == 'LEASE_EXPIRED'
    denied = write('/safety/estop/reset', 409, state()['safety']['revision'], **plain_fields)
    assert denied['error']['code'] == 'LEASE_EXPIRED'
    lease = write('/control/leases', 201, state()['control']['revision'])
    fields = {key: lease[key] for key in ('lease_id', 'lease_epoch')}
    write('/safety/estop/soft', 422, state()['safety']['revision'], active=False, **fields)
    assert write('/safety/estop/reset', 200, state()['safety']['revision'],
                 clear_app_soft=True, **fields)['reset_outcome'] == 'RESET_ONLY'
    print('PASS no-task soft stop and idempotent receipt, independent release disabled', flush=True)

    def quick():
        safe(lambda s: s['soft_continue_available'])
        selected = get_task()
        target = dict(task_id=selected['task_id'], execution_epoch=selected['execution_epoch'],
                      task_revision=selected['revision'])
        reply = write('/safety/estop/reset', 200, state()['safety']['revision'],
                      clear_app_soft=True, continue_task=target, **fields)
        assert reply['reset_outcome'] == 'CONTINUED' and not reply['safety']['estop_latched']
        return task_is(lambda task: task['status'] == 'RUNNING')

    renewals = itertools.count(1)
    def renew():
        write('/control/leases/' + lease['lease_id'] + '/renew', 200,
              state()['control']['revision'], renew_seq=str(next(renewals)), **fields)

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
        renew()
        snapshot = state()
        kind = 'navigate_to_pose' if len(points) == 1 else 'navigate_through_poses'
        goals = {'goal': points[0]} if len(points) == 1 else {'goals': points}
        request = dict(vehicle_id=args.vehicle, request_id=str(uuid.uuid4()),
                       expected_revision=snapshot['control']['revision'],
                       binding=snapshot['localization']['binding'], type=kind, **goals, **fields)

        def submit_ready():
            reply = client.request('POST', '/tasks', (202, 503), request, token)
            if 'task' in reply:
                return reply['task']
            assert reply['error']['code'] == 'NOT_READY'
            return None

        return eventually(submit_ready, timeout=2.)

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
    with board.lock:
        board.burst_next = True
    eventually(lambda: not board.burst_next)
    after_burst = time.monotonic()
    time.sleep(.3)
    assert get_task()['status'] == 'RUNNING' and board_motion(board, after_burst)
    assert len(sim.goals) == 1
    print('PASS short contiguous STATE batch preserves the active grant and original Goal', flush=True)
    asserted = soft(True)
    assert asserted['app_soft_estop_active'] is True and asserted['chassis_estop_active'] is False
    waiting = task_is(lambda task: task['status'] == 'WAIT_ESTOP')
    assert not waiting['resume_allowed'] and len(sim.goals) == 1
    safe(lambda info: info['velocity_source'] == 'NONE')
    cut = time.monotonic()
    time.sleep(.15)
    assert not board_motion(board, cut)
    assert action('continue', 404)['error']['code'] == 'NOT_FOUND'
    continued = quick()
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
    eventually(lambda: (t := state().get('active_task')) and t['task_id'] == multi['task_id'] and
               t['status'] == 'RUNNING')
    assert soft(True)['app_soft_estop_active']
    task_is(lambda task: task['status'] == 'WAIT_ESTOP')
    time.sleep(.15)
    assert quick()['execution_epoch'] == multi['execution_epoch']
    assert len(sim.through_goals) == 1
    board.safety = 5
    safe(lambda info: info['remote_estop_active'] is True)
    task_is(lambda task: task['status'] == 'WAIT_ESTOP')
    assert soft(True)['chassis_estop_active'] is True
    board.safety = 7
    safe(lambda info: info['body_estop_active'] is True)
    board.safety = 6
    safe(lambda info: info['remote_estop_active'] is False and info['chassis_estop_active'] is True)
    assert not state()['safety']['soft_continue_available']
    write('/safety/estop/reset', 409, state()['safety']['revision'], clear_app_soft=True, **fields)
    # The task timer expires without any operator request or renewal.
    time.sleep(3.15)
    board.safety = 4
    safe(lambda info: info['chassis_estop_active'] is False)
    lease = write('/control/leases', 201, state()['control']['revision'])
    fields = {key: lease[key] for key in ('lease_id', 'lease_epoch')}
    assert action('continue', 404)['error']['code'] == 'NOT_FOUND'
    assert write('/safety/estop/reset', 200, state()['safety']['revision'],
                 clear_app_soft=True, **fields)['reset_outcome'] == 'RESET_ONLY'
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
    assert write('/safety/estop/reset', 200, state()['safety']['revision'],
                 clear_app_soft=True, **fields)['reset_outcome'] == 'RESET_ONLY'
    with board.lock:
        board.left = board.right = -1.
    for bits, valid, expected in ((8, 7, 'PARK'), (12, 7, None), (4, 7, 'AUTO'),
                                  (8, 3, None), (0, 7, 'MANUAL')):
        with board.lock:
            board.safety, board.valid = bits, valid
        safe(lambda s: s['drive_mode'] == expected and s['standstill_confirmed'] is False)
        eventually(lambda: (state()['speed'] or {}).get('linear_x_mps', 0) < 0)
    board.left = board.right = 0.
    print('PASS park/manual/auto/reserved/invalid modes with reverse wheel feedback', flush=True)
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
    if args.program_backend is not None:
        sim = StatusFixture(node, root, board)
    else:
        sim = CrossHostFixture(node, root, board) if args.p1_7 or args.timing else Fixture(node)
    if args.p1_7 or args.timing or args.program_backend is not None:
        board.transmitted = deque(maxlen=256)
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
    launch('aether_velocity_arbiter', 'velocity_arbiter')
    launch('aether_task_executor', 'task_executor', {
        'vehicle_id': args.vehicle, 'state_file': str(root / 'task.cbor'),
        'isolated_program_backend': args.program_backend or 'disabled'})
    launch('aether_vehicle_gateway', 'gateway', {
        'vehicle_id': args.vehicle, 'vehicle_name': 'P1 isolated track',
        'bind_addresses': list(dict.fromkeys(['127.0.0.1', args.bind])),
        'port': args.port, 'identity_directory': str(identity)})
    wait_https(client, stopping)
    if args.timing:
        from track_p1_timing import exercise_timing
        exercise_timing(client, root, args, sim)
        return
    if args.program_backend is not None and not args.serve_program_status:
        from track_p1_program import exercise_program
        exercise_program(client, root, args, sim)
        return
    if args.p1_7 or args.serve_program_status:
        eventually(lambda: sim.latest.get('drive', {}).get('healthy') and sim.latest.get('arbiter'))
        control_path = root / 'control.sock'
        cleanup.callback(control_path.unlink, missing_ok=True)
        for role in ('operator', 'observer'):
            for extension in ('json', 'tmp'):
                cleanup.callback((root / f'{role}-ticket.{extension}').unlink, missing_ok=True)
        with socketserver.UnixStreamServer(str(control_path), FixtureControl) as server:
            server.fixture = sim
            server.timeout = .1
            os.chmod(control_path, 0o600)
            print('READY', args.vehicle, f'https://{args.bind}:{args.port}', control_path, flush=True)
            while not stopping():
                server.handle_request()
        return
    if not args.terminal:
        exercise(client, root, args, sim, board)
        return
    eventually(lambda: bool(sim.odometry))
    ticket = fixture_code(identity, args.terminal, args.port, args.bind)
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
    parser.add_argument('--vehicle', default='aether-track-p1')
    parser.add_argument('--terminal', help='Serve a dedicated Windows fixture until explicitly stopped')
    parser.add_argument('--p1-7', action='store_true', help='Serve P1-7 with local fixture controls')
    parser.add_argument('--timing', action='store_true', help='Exercise local monotonic P1-7 boundaries')
    parser.add_argument('--program-backend', choices=('disabled', 'success', 'failure'))
    parser.add_argument('--serve-program-status', action='store_true', help='Serve the Windows P1 status fixture')
    args = parser.parse_args()
    assert args.directory.is_absolute()
    assert os.environ.get('ROS_DOMAIN_ID') in ('203', '204', '206', '207')
    assert os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
    if args.timing and (args.p1_7 or args.terminal or args.bind != '127.0.0.1' or
                        os.environ['ROS_DOMAIN_ID'] != '203'):
        parser.error('Timing scenarios run only on loopback in the independent domain 203')
    if args.p1_7:
        from track_p1_ops import ADDRESS, PORT, ROOT
        if (args.directory, args.port, args.bind, args.vehicle, os.environ['ROS_DOMAIN_ID']) != (
                ROOT, PORT, ADDRESS, 'aether-track-p1-7', '204') or args.terminal:
            parser.error('Use the dedicated P1-7 directory, port, identity and ROS domain')
    if args.serve_program_status:
        from track_p1_ops import ADDRESS, STATUS_PORT, STATUS_ROOT
        if (args.directory, args.port, args.bind, args.vehicle, os.environ['ROS_DOMAIN_ID'],
                args.program_backend) != (STATUS_ROOT, STATUS_PORT, ADDRESS,
                'aether-program-test-win', '207', 'disabled'):
            parser.error('Use the dedicated program status fixture with the default backend')
    elif args.program_backend is not None and (args.bind != '127.0.0.1' or
            os.environ['ROS_DOMAIN_ID'] != '206' or not args.vehicle.startswith('aether-program-test-')):
        parser.error('Program backend tests run only on loopback in domain 206')
    halted = threading.Event()
    with ExitStack() as cleanup:
        for sig in (signal.SIGINT, signal.SIGTERM):
            cleanup.callback(signal.signal, sig, signal.signal(sig, lambda *_: halted.set()))
        run(args, cleanup, halted.is_set)


if __name__ == '__main__':
    main()
