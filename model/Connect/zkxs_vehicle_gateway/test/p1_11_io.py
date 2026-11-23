"""Isolated serial board and media IO for the full real-Nav2 fixture."""

from array import array
from collections import deque
import json
import socketserver
import struct
import subprocess
import threading
import time

from action_msgs.msg import GoalStatusArray
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TwistStamped
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from zkxs_task_executor.msg import TaskView
from zkxs_velocity_arbiter.msg import ArbiterStatus, DriveSafety

from track_p1 import Board, FixtureControl, RADIUS, TRACK
from live_gateway import provision
import uuid


class FullIo:
    def __init__(self, node, rig, root):
        self.node, self.rig, self.root = node, rig, root
        self.board = Board(root)
        self.board.transmitted = deque(maxlen=500)
        self.board.commands = deque(maxlen=500)
        self.origin = time.monotonic()
        self.lock = threading.RLock()
        self.state_samples = 0
        self.last_state_stamp = 0
        self.state_intervals = []
        self.drive = {}
        self.arbiter = {}
        self.task = {}
        self.goals = {}
        self.rgb = node.create_publisher(Image, '/camera/color/image_raw', qos_profile_sensor_data)
        self.depth = node.create_publisher(Image, '/camera/depth/image_raw', qos_profile_sensor_data)
        self.media = {}
        self.media_on = True
        self.rgb_data = array('B', bytes((60, 115, 200)) * (320 * 240))
        self.depth_data = array('B', struct.pack('<H', 1450) * (320 * 240))
        self.last_tx_check = self.origin
        self.last_tx = None
        node.create_timer(.10, self.publish_media)
        node.create_timer(1., self.record_timing)
        node.create_subscription(DriveSafety, '/control/drive_safety', self.feedback, 4)
        node.create_subscription(DiagnosticArray, '/diagnostics', self.serial_diagnostics, 10)
        node.create_subscription(ArbiterStatus, '/control/arbiter_status', self.authority, 4)
        node.create_subscription(TaskView, '/task_executor/view', self.task_view,
                                 QoSProfile(depth=16, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        for topic in ('navigate_to_pose', 'navigate_through_poses', 'follow_path'):
            node.create_subscription(GoalStatusArray, f'/{topic}/_action/status',
                lambda value, action=topic: self.goal_status(action, value),
                QoSProfile(depth=8, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.destroy_publisher(rig.drive)
        rig.drive = self
        self.rig_tick = rig.tick
        rig.tick = self.tick
        self.path = root / 'control.sock'
        self.server = socketserver.UnixStreamServer(str(self.path), FixtureControl)
        self.server.fixture = self
        self.path.chmod(0o600)
        self.worker = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.worker.start()

    def close(self):
        self.server.shutdown()
        self.worker.join(timeout=3)
        self.server.server_close()
        self.path.unlink(missing_ok=True)
        self.board.close()

    def publish(self, _unused):
        # Rig's fake DriveSafety is discarded. Only the real serial driver publishes it.
        pass

    def tick(self):
        with self.board.lock:
            last = self.board.commands[-1] if self.board.commands else None
            forward = yaw = 0.
            if last and time.monotonic() - last[0] < .1 and self.board.safety == 4:
                forward, yaw = last[2:]
            self.board.left = (forward - yaw * TRACK / 2) * .50 / RADIUS
            self.board.right = (forward + yaw * TRACK / 2) * .50 / RADIUS
        command = TwistStamped()
        command.header.stamp = self.node.get_clock().now().to_msg()
        command.twist.linear.x, command.twist.angular.z = forward, yaw
        key = '/control/cmd_vel'
        original = self.rig.latest.get(key)
        self.rig.latest[key] = command
        try:
            self.rig_tick()
        finally:
            if original is None:
                self.rig.latest.pop(key, None)
            else:
                self.rig.latest[key] = original

    def event(self, kind, **items):
        with self.lock, (self.root / 'events.jsonl').open('a', encoding='utf8') as out:
            out.write(json.dumps(dict(kind=kind, t_ms=round((time.monotonic() - self.origin)*1000, 3),
                                      **items), separators=(',', ':')) + '\n')

    def record(self, name, value):
        with self.lock:
            if getattr(self, name) != value:
                setattr(self, name, value)
                self.event(name, **value)

    def feedback(self, message):
        self.record('drive', {key: getattr(message, key) for key in (
            'state_fresh', 'board_online', 'healthy', 'mode_valid', 'automatic_mode',
            'remote_estop', 'remote_estop_valid', 'body_estop', 'body_estop_valid',
            'standstill', 'chassis_fault', 'chassis_fault_valid')})
        stamp = message.stamp.sec * 10**9 + message.stamp.nanosec
        if message.state_fresh and stamp > self.last_state_stamp:
            if self.last_state_stamp:
                self.state_intervals.append(round((stamp - self.last_state_stamp) / 10**6, 3))
            self.last_state_stamp = stamp
            self.state_samples += 1

    def authority(self, message):
        self.record('arbiter', {key: getattr(message, key) for key in (
            'state', 'source', 'lease_epoch', 'estop_active', 'estop_latched', 'standstill_confirmed',
            'reason')})

    def serial_diagnostics(self, message):
        for status in message.status:
            if status.name == 'track_sdk/serial':
                self.event('serial_diagnostics', feedback=status.message,
                           counters={item.key: int(item.value) for item in status.values
                                     if item.key.startswith(('state_', 'heartbeat_timeout_',
                                       'serial_', 'frame_reject_', 'max_fresh_state_'))})

    def task_view(self, message):
        task = message.task
        self.record('task', {key: getattr(task, key) for key in (
            'task_id', 'status', 'revision', 'execution_epoch', 'reason', 'remaining_poses',
            'next_goal_index')} | {'resume_allowed': message.resume_allowed})

    def goal_status(self, action, message):
        with self.lock:
            for item in message.status_list:
                goal = bytes(item.goal_info.goal_id.uuid).hex()
                status = dict(uuid=goal, action=action, status=item.status)
                if self.goals.get(goal) != status:
                    self.goals[goal] = status
                    self.event('goal', **status)

    def record_timing(self):
        with self.board.lock:
            now = time.monotonic()
            frames = [instant for _, instant in self.board.transmitted if instant > self.last_tx_check]
            self.last_tx_check = now
        timeline = ([self.last_tx] if self.last_tx is not None else []) + frames
        sent = [round((right - left) * 1000, 3) for left, right in zip(timeline, timeline[1:])]
        if frames:
            self.last_tx = frames[-1]
        self.event('state_timing', observed_samples=self.state_samples,
                   observed_stamp_intervals_ms=self.state_intervals, fresh=self.drive.get('state_fresh'),
                   sent_samples=len(frames), sent_intervals_ms=sent)
        self.state_intervals = []

    def publish_media(self):
        subscribers = {'rgb': self.rgb.get_subscription_count(), 'depth': self.depth.get_subscription_count(),
                       'raw_cloud': self.rig.cloud.get_subscription_count()}
        self.record('media', subscribers)
        if not self.media_on:
            return
        for key, publisher, encoding, step, data in (
                ('rgb', self.rgb, 'bgr8', 960, self.rgb_data),
                ('depth', self.depth, '16UC1', 640, self.depth_data)):
            if subscribers[key]:
                message = Image(width=320, height=240, encoding=encoding, step=step, data=data)
                message.header.stamp = self.node.get_clock().now().to_msg()
                message.header.frame_id = 'fixture_camera'
                publisher.publish(message)

    def operate(self, payload):
        command = payload.get('command')
        if command == 'set':
            choices = {'remote': ('on', 'off'), 'body': ('on', 'off'), 'state': ('on', 'off'),
                       'mode': ('auto', 'manual', 'unknown'), 'chassis': ('online', 'fault', 'unknown'),
                       'media': ('on', 'off'), 'near': ('on', 'off'), 'path': ('on', 'off')}
            controls = {key: payload[key] for key in choices if payload.get(key) is not None}
            if not controls or any(value not in choices[key] for key, value in controls.items()):
                raise ValueError('Invalid full-fixture input')
            pulse = payload.get('pulse_ms')
            if pulse is not None and (type(pulse) is not int or not 100 <= pulse <= 2000 or
                                      controls.get('remote') != 'on'):
                raise ValueError('Remote pulse requires --remote on and 100–2000 ms')
            self.set_inputs(controls)
            if pulse is not None:
                time.sleep(pulse / 1000)
                self.set_inputs({'remote': 'off'})
            return {'applied': controls}
        if command != 'snapshot':
            raise ValueError('Unknown full-fixture command')
        with self.lock, self.board.lock:
            return dict(drive=self.drive, arbiter=self.arbiter, task=self.task, goals=list(self.goals.values()),
                        media=self.media, serial={'samples': self.state_samples,
                        'last_command': self.board.commands[-1][1:] if self.board.commands else None})

    def set_inputs(self, controls):
        with self.board.lock:
            for key, bit in [('remote', 1), ('body', 2)]:
                if key in controls:
                    self.board.safety = (self.board.safety | bit if controls[key] == 'on'
                                         else self.board.safety & ~bit)
            if 'state' in controls:
                self.board.state_enabled = controls['state'] == 'on'
            if 'mode' in controls:
                mode = controls['mode']
                self.board.valid = self.board.valid & ~4 if mode == 'unknown' else self.board.valid | 4
                self.board.safety = self.board.safety | 4 if mode == 'auto' else self.board.safety & ~4
            if 'chassis' in controls:
                self.board.fault_state = int(controls['chassis'] != 'online')
                self.board.fault_valid = 0 if controls['chassis'] == 'unknown' else 0x7f
        if 'media' in controls:
            self.media_on = controls['media'] == 'on'
        for key, name in [('near', 'fixture-block'), ('path', 'fixture-path-block')]:
            if controls.get(key) == 'on':
                (self.root / name).touch(mode=0o600)
            elif controls.get(key) == 'off':
                (self.root / name).unlink(missing_ok=True)
        self.event('inject', **controls)


def initialize_map(client, identity, rig, vehicle, create_map):
    terminal = 'p1-11-bootstrap'
    # Resume the same fixture without resetting the Windows pairings or keeping its old bootstrap session.
    subprocess.run(['ros2', 'run', 'zkxs_vehicle_gateway', 'gateway_identity.py', '--directory',
                    str(identity), 'revoke', '--terminal', terminal],
                   check=True, stdout=subprocess.DEVNULL)
    ticket = provision(identity, terminal, 'operator', client.port)
    token = client.request('POST', '/pair', 200, {
        key: ticket[key] for key in ('vehicle_id', 'terminal_id', 'pairing_code')})['access_token']

    def state():
        return client.request('GET', '/state', 200, token=token)

    def post(path, status, **fields):
        body = dict(vehicle_id=vehicle, request_id=str(uuid.uuid4()),
                    expected_revision=state()['control']['revision'], **fields)
        return client.request('POST', path, status, body, token)

    def wait(check, timeout=35):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rig.spin()
            if value := check():
                return value
        raise AssertionError('Full-fixture boot did not become ready')

    wait(lambda: (snapshot := state())['capabilities']['localization_mode_control'] and
         snapshot['health']['chassis'] == 'ONLINE')

    def post_fresh(path, status, **fields):
        def attempt():
            reply = post(path, (status, 409), **fields)
            code = reply.get('error', {}).get('code')
            if code == 'STALE_REVISION':
                return None
            if code:
                raise RuntimeError(reply['error'])
            return reply

        return wait(attempt, 5)

    def run_job(route, **options):
        lease = post_fresh('/control/leases', 201)
        fields = {key: lease[key] for key in ('lease_id', 'lease_epoch')}
        try:
            job = post_fresh(route, 202, **fields, **options)['job']
        finally:
            def released():
                response = post('/control/leases/' + lease['lease_id'] + '/release', (200, 409), **fields)
                code = response.get('error', {}).get('code')
                if code == 'STALE_REVISION':
                    return False
                if code not in (None, 'LEASE_EXPIRED'):
                    raise RuntimeError(response['error'])
                return True

            wait(released, 5)

        def done():
            result = client.request('GET', '/jobs/' + job['job_id'], 200, token=token)['job']
            if result['status'] == 'FAILED':
                raise RuntimeError((result['stage'], result['error']))
            return result if result['status'] == 'SUCCEEDED' else None

        return wait(done, 50)

    run_job('/localization/mode', mode='mapping')
    if create_map:
        run_job('/maps/save', map_id='sim_airy', version='v1')
    saved = run_job('/localization/mode', mode='saved_map', map_id='sim_airy', version='v1')
    run_job('/localization/initial_pose', binding=saved['binding'],
            pose=dict(x_m=.1, y_m=-.1, yaw_rad=.08))
    wait(lambda: state()['health']['navigation'] == 'READY')
    subprocess.run(['ros2', 'run', 'zkxs_vehicle_gateway', 'gateway_identity.py', '--directory',
                    str(identity), 'revoke', '--terminal', terminal],
                   check=True, stdout=subprocess.DEVNULL)
