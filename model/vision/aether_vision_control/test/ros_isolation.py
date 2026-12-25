"""Exercise the installed Vision launch, Task and arbiter with synthetic input."""

import json
import os
import signal
import time
import uuid
from pathlib import Path

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, TwistStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from aether_task_executor.msg import ControlLease, VisionEndpoint, VisionView
from aether_task_executor.srv import SetVision
from aether_velocity_arbiter.msg import ArbiterStatus, AuthorizedTwist, DriveSafety, SpeedAuthorization


VEHICLE = 'p2-isolated-vision'
FRAME = 'synthetic_color_optical_frame'


def time_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class Bench(Node):
    def __init__(self):
        super().__init__('p2_vision_bench')
        self.scene = ('tag', ('0',), .915)
        self.camera_on = True
        self.replay_stamp = None
        self.command = (0., 0.)
        self.feedback = (0., 0.)
        self.endpoint = None
        self.view = None
        self.arbiter = None
        self.wire = []
        self.outputs = []
        self.captures = set()
        self.lease = self.create_publisher(ControlLease, '/task_executor/control_lease', 1)
        self.drive = self.create_publisher(DriveSafety, '/control/drive_safety', 10)
        self.mjpg = os.environ.get('P2_COLOR_INPUT', 'raw') == 'mjpg'
        self.nv12 = os.environ.get('P2_COLOR_INPUT') == 'nv12'
        self.results = []
        self.notices = {}
        self.invalid_depth = False
        if self.nv12:
            from aether_nv12_frame.msg import Nv12Frame, VisionFrameResult
            self.create_subscription(VisionFrameResult, '/vision/results/frame', self.results.append,
                                     qos_profile_sensor_data)
            self.create_subscription(Nv12Frame, '/camera/color/nv12/frame',
                                     lambda d: self.notices.update({(d.generation, d.seq): d}),
                                     qos_profile_sensor_data)
        self.color = self.create_publisher(
            CompressedImage if self.mjpg else Image,
            '/fixture/nv12_input' if self.nv12 else
            '/camera/color/image_raw/compressed' if self.mjpg else '/camera/color/image_raw',
            qos_profile_sensor_data)
        self.depth = self.create_publisher(Image, '/camera/depth/image_raw', qos_profile_sensor_data)
        self.info = self.create_publisher(CameraInfo, '/camera/color/camera_info', qos_profile_sensor_data)
        self.create_subscription(VisionEndpoint, '/vision/control/status', self.on_endpoint, 1)
        self.create_subscription(VisionView, '/aether_task_executor/vision_state', self.on_view, 1)
        self.create_subscription(ArbiterStatus, '/control/arbiter_status', self.on_arbiter, 1)
        self.create_subscription(AuthorizedTwist, '/vision/cmd_vel', self.on_wire,
                                 qos_profile_sensor_data)
        self.create_subscription(TwistStamped, '/control/cmd_vel', self.on_output, 10)
        self.client = self.create_client(SetVision, '/aether_task_executor/set_vision')
        self.tf = StaticTransformBroadcaster(self)
        transform = TransformStamped()
        transform.header.frame_id = 'base_link'
        transform.child_frame_id = FRAME
        transform.transform.translation.x = 0.04
        transform.transform.translation.z = 0.35
        (transform.transform.rotation.x, transform.transform.rotation.y,
         transform.transform.rotation.z, transform.transform.rotation.w) = (-.5, .5, -.5, .5)
        self.tf.sendTransform(transform)
        self.create_timer(.02, self.step)
        self.create_timer(1 / 15, self.frame)
        self.last_scene = None
        self.data = None

    def on_endpoint(self, value):
        self.endpoint = value

    def on_view(self, value):
        self.view = value

    def on_arbiter(self, value):
        self.arbiter = value

    def on_wire(self, value):
        self.wire.append((value.lease_epoch, value.seq, time_ns(value.command.header.stamp),
                          value.command.twist.linear.x, value.command.twist.angular.z))

    def on_output(self, value):
        self.command = (value.twist.linear.x, value.twist.angular.z)
        self.outputs.append(self.command)

    def step(self):
        stamp = self.get_clock().now().to_msg()
        self.feedback = tuple(
            target + 0.6 * (current - target)
            for current, target in zip(self.feedback, self.command))
        stopped = max(map(abs, self.feedback)) < .001
        self.drive.publish(DriveSafety(stamp=stamp, healthy=True, standstill=stopped,
                                     board_feedback=True, board_online=True, state_fresh=True,
                                     remote_estop_valid=True, body_estop_config_known=True,
                                     mode_valid=True, automatic_mode=True, standstill_valid=True))
        self.lease.publish(ControlLease(stamp=stamp, active=True, lease_id='isolation-lease',
                                       principal='fixture', lease_epoch=1, revision=1))

    def render(self):
        kind, identities, forward_distance = self.scene
        optical_depth = forward_distance - .04
        # drawMarker excludes white margins. QR uses aligned depth regardless of image size.
        side = .05 if kind == 'tag' else .16
        size = round(420 * side / optical_depth)
        canvas = np.full((480, 640), 255, dtype=np.uint8)
        depths = np.full((480, 640), round(optical_depth * 1000), dtype='<u2')
        columns = (320,) if len(identities) == 1 else (218, 422)
        for identity, center in zip(identities, columns):
            if kind == 'tag':
                dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
                pattern = cv2.aruco.drawMarker(dictionary, int(identity), size)
            else:
                qr = cv2.QRCodeEncoder_create().encode(identity)
                pattern = cv2.resize(qr, (size, size), interpolation=cv2.INTER_NEAREST)
            top, left = 240 - size // 2, center - size // 2
            canvas[top:top + size, left:left + size] = pattern
        if self.mjpg:
            ok, canvas = cv2.imencode('.jpg', cv2.cvtColor(canvas, cv2.COLOR_GRAY2BGR))
            assert ok
        return canvas.tobytes(), depths.tobytes()

    def frame(self):
        if not self.camera_on:
            return
        if self.scene != self.last_scene:
            self.data = self.render()
            self.last_scene = self.scene
        stamp = self.replay_stamp or self.get_clock().now().to_msg()
        self.captures.add(time_ns(stamp))
        color, depth = self.data
        if self.invalid_depth:
            depth = bytes(len(depth))
        self.depth.publish(Image(header=self.header(stamp), width=640, height=480,
                                 step=1280, encoding='16UC1', data=depth))
        self.info.publish(CameraInfo(header=self.header(stamp), width=640, height=480,
                                     distortion_model='plumb_bob',
                                     k=[420., 0., 320., 0., 420., 240., 0., 0., 1.]))
        if self.mjpg:
            self.color.publish(CompressedImage(header=self.header(stamp), format='jpeg', data=color))
        else:
            self.color.publish(Image(header=self.header(stamp), width=640, height=480,
                                     step=640, encoding='mono8', data=color))

    @staticmethod
    def header(stamp):
        from std_msgs.msg import Header
        return Header(stamp=stamp, frame_id=FRAME)

    def until(self, predicate, label, timeout=5.):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() > deadline:
                raise AssertionError(
                    f'{label}: endpoint={self.endpoint}; view={self.view}; '
                    f'arbiter={self.arbiter}; output={self.command}; wire={self.wire[-4:]}')
            rclpy.spin_once(self, timeout_sec=.02)

    def hold_zero(self, label, duration=.38):
        start = len(self.outputs)
        deadline = time.monotonic() + duration
        self.until(lambda: time.monotonic() >= deadline, label)
        values = self.outputs[start:]
        assert len(values) >= 8 and all(v == w == 0 for v, w in values), label

    def subscribers(self):
        color = self.color.topic_name
        if self.nv12:
            color = '/camera/color/nv12/frame'
            assert not self.count_subscribers('/camera/color/image_raw')
            assert not self.count_subscribers('/camera/color/image_raw/compressed')
        return tuple(sum(endpoint.node_name == 'aether_vision_control'
                         for endpoint in self.get_subscriptions_info_by_topic(topic)) for topic in (
            color, '/camera/depth/image_raw', '/camera/color/camera_info'))

    def change(self, vision_id, active=True, rejected=False):
        request = SetVision.Request(stamp=self.get_clock().now().to_msg(), vehicle_id=VEHICLE,
                                    principal='fixture', lease_id='isolation-lease', lease_epoch=1,
                                    expected_revision=1, request_id=str(uuid.uuid4()),
                                    vision_id=vision_id, active=active)
        pending = self.client.call_async(request)
        self.until(pending.done, 'Task service reply')
        reply = pending.result()
        if rejected:
            assert reply.error_code == 'INVALID_ARGUMENT', reply
            return
        assert reply.result == 'PENDING' and not reply.error_code, reply
        self.until(lambda: self.view is not None and self.view.result == 'SUCCEEDED' and
                   self.view.request_id == request.request_id and
                   self.view.current_vision_id == (vision_id if active else 0),
                   f'Task transition for {vision_id}: {active}')

    @staticmethod
    def crash_vision():
        launch_pid = int(os.environ['P2_VISION_LAUNCH_PID'])
        # L4T kernels may omit /proc/PID/task/TID/children. Only target this launch's child.
        nodes = []
        for process in Path('/proc').glob('[0-9]*'):
            try:
                if (process / 'exe').resolve().name not in (
                        'vision_control_node', 'test_nv12_runtime'):
                    continue
                status = (process / 'status').read_text().splitlines()
                if any(line.split() == ['PPid:', str(launch_pid)] for line in status):
                    nodes.append(int(process.name))
            except (FileNotFoundError, ProcessLookupError, PermissionError):
                continue
        assert len(nodes) == 1, nodes
        os.kill(nodes[0], signal.SIGKILL)

    def close(self):
        if 'P0_TEST_IDS' in os.environ:
            expected = json.loads(os.environ['P0_TEST_IDS'])
            self.until(lambda: self.client.service_is_ready() and self.endpoint is not None and
                       list(self.endpoint.available_vision_ids) == expected and self.view is not None and
                       list(self.view.available_vision_ids) == expected and self.arbiter is not None and
                       self.arbiter.standstill_confirmed, 'Vision and Task lists')
            self.hold_zero('passive endpoint')
            if expected == [2]:
                self.change(1, rejected=True)
                self.hold_zero('Task rejected disabled AprilTag')
            assert not self.wire and self.subscribers() == (0, 0, 0)
            assert self.arbiter.source == SpeedAuthorization.NONE
            print('Vision and Task list verified', expected)
            return
        self.until(lambda: self.client.service_is_ready() and self.endpoint is not None and
                   set(self.endpoint.available_vision_ids) == {1, 2} and self.view is not None and
                   set(self.view.available_vision_ids) == {1, 2} and self.arbiter is not None and
                   self.arbiter.standstill_confirmed, 'production endpoints')
        self.hold_zero('startup is passive')
        assert not self.wire
        assert self.subscribers() == (0, 0, 0), self.subscribers()

        self.scene = ('tag', ('0', '1'), .915)
        self.change(1)
        self.until(lambda: self.subscribers() == (1, 1, 1), 'active camera subscriptions')
        other = '/camera/color/image_raw' if self.mjpg else '/camera/color/image_raw/compressed'
        assert self.count_subscribers(other) == 0
        print('camera subscribers idle/active: (0, 0, 0) / (1, 1, 1)', flush=True)
        self.hold_zero('two valid tags are ambiguous')
        self.scene = ('tag', ('0',), .915)
        self.until(lambda: self.command[0] > 0, 'AprilTag locks only tag 0')
        tag_epoch = self.wire[-1][0]
        self.scene = ('tag', ('1',), .915)
        self.until(lambda: self.command == (0., 0.), 'loss of tag 0 stops')
        self.hold_zero('tag 1 does not replace tag 0')
        self.scene = ('tag', ('0',), .915)
        self.until(lambda: self.command[0] > 0, 'tag 0 relocks without new enable')
        self.scene = ('tag', ('0',), .61)
        self.until(lambda: self.command == (0., 0.) and self.arbiter.standstill_confirmed,
                   'AprilTag reaches distance and stops')
        self.hold_zero('AprilTag settling')
        self.scene = ('tag', ('0',), .915)
        self.hold_zero('completed AprilTag does not follow a moved tag')
        assert self.endpoint.status == VisionEndpoint.READY
        print(f'AprilTag settled and latched, authorization {tag_epoch}', flush=True)

        self.scene = ('qr', ('QR-A',), 1.25)
        self.change(2)
        self.until(lambda: self.command[0] > 0, 'QR starts from depth fallback')
        if self.nv12:
            self.until(lambda: self.results and self.results[-1].vision_id == 2 and
                       self.results[-1].targets, 'QR recognition')
            tag = next(msg for msg in self.results if msg.vision_id == 1 and msg.targets)
            qr = self.results[-1]
            assert qr.command_generation > tag.command_generation > 0
            assert tag.targets[0].label.startswith('tag36h11:')
            assert qr.targets[0].label == 'QR' and qr.targets[0].distance_valid
            assert abs(qr.targets[0].distance_m - 1.25) < .02
            self.invalid_depth = True
            self.until(lambda: self.results[-1].targets and
                       not self.results[-1].targets[0].distance_valid and self.command == (0., 0.),
                       'invalid depth must clear distance and stop')
            assert self.results[-1].targets[0].distance_m == 0
            self.invalid_depth = False
            self.scene = ('qr', (), 1.25)
            self.until(lambda: self.results[-1].status == 2 and not self.results[-1].targets,
                       'empty recognition')
            self.scene = ('qr', ('QR-A',), 1.25)
            self.until(lambda: self.command[0] > 0, 'same QR resumes')
        qr_epoch = self.wire[-1][0]
        assert qr_epoch > tag_epoch
        self.scene = ('qr', ('QR-A',), .61)
        self.until(lambda: self.command == (0., 0.), 'QR reaches follower distance')
        self.hold_zero('QR at distance')
        self.scene = ('qr', ('QR-A',), 1.25)
        self.until(lambda: self.command[0] > 0, 'QR follows the moved target')
        self.scene = ('qr', ('QR-A', 'QR-A'), 1.25)
        self.until(lambda: self.command == (0., 0.), 'duplicate QR identities stop')
        self.hold_zero('duplicate cannot replace locked code')
        self.scene = ('qr', ('QR-B',), 1.25)
        self.hold_zero('different QR content cannot replace locked code')
        self.replay_stamp = self.get_clock().now().to_msg()
        self.replay_stamp.sec -= 1
        self.scene = ('qr', ('QR-A',), 1.25)
        self.hold_zero('stale replay cannot move the vehicle', .18)
        self.replay_stamp = None
        self.until(lambda: self.command[0] > 0, 'new QR observation relocks original content')
        self.change(2, False)
        self.until(lambda: self.subscribers() == (0, 0, 0), 'explicit stop releases camera')
        self.hold_zero('explicit stop latches zero')
        print('camera subscribers after explicit stop: (0, 0, 0)', flush=True)

        # No first frame: keep the grant, but do not move. An ordinary empty
        # scene must not consume the later three-second input-fault budget.
        self.camera_on = False
        self.change(2)
        self.until(lambda: self.arbiter.source == SpeedAuthorization.VISION,
                   'waiting for camera with Vision grant')
        epoch = self.arbiter.lease_epoch
        self.hold_zero('cold camera publishes zeros', .55)
        self.scene = ('qr', (), 1.25)
        self.camera_on = True
        self.hold_zero('valid empty frames keep the session alive', 3.3)
        assert self.endpoint.status == VisionEndpoint.READY and not self.endpoint.input_locked
        self.scene = ('qr', ('QR-A',), 1.25)
        self.until(lambda: self.command[0] > 0, 'QR resumes after explicit start')
        self.camera_on = False
        self.until(lambda: self.command == (0., 0.), 'dropout stops motion', .45)
        start = len(self.wire)
        self.hold_zero('short dropout holds zero', .8)
        zeros = self.wire[start:]
        assert 12 <= len(zeros) <= 20, zeros
        assert all(e == epoch and v == w == 0 for e, _, _, v, w in zeros)
        assert self.view.phase == 'RUNNING' and self.arbiter.source == SpeedAuthorization.VISION
        assert not self.endpoint.input_locked
        self.camera_on = True
        self.scene = ('qr', ('QR-B',), 1.25)
        self.hold_zero('different target cannot restart motion after a dropout')
        self.scene = ('qr', ('QR-A',), 1.25)
        self.until(lambda: self.command[0] > 0, 'same QR resumes after short dropout')
        assert self.arbiter.lease_epoch == epoch
        print(f'QR short dropout: {len(zeros)} zeros in 0.8 s, same epoch {epoch}', flush=True)
        if self.mjpg:
            self.data = (b'\xff\xd8broken\xff\xd9', self.data[1])
        else:
            self.camera_on = False
        self.until(lambda: self.command == (0., 0.), 'unusable camera input stops motion')
        self.hold_zero('long dropout latches zero', 3.3)
        self.until(lambda: self.subscribers() == (0, 0, 0), 'fault releases camera')
        self.until(lambda: self.endpoint.status == VisionEndpoint.READY and
                   self.endpoint.input_locked, 'input timeout reported without losing READY')
        locked_generation = self.endpoint.generation
        start = len(self.wire)
        self.last_scene = None
        self.camera_on = True
        self.hold_zero('long dropout requires explicit stop and re-enable', .8)
        zeros = self.wire[start:]
        assert 12 <= len(zeros) <= 20, zeros
        assert all(e == epoch and v == w == 0 for e, _, _, v, w in zeros)
        assert self.endpoint.generation == locked_generation and self.endpoint.input_locked
        assert self.endpoint.status == VisionEndpoint.READY and self.subscribers() == (0, 0, 0)
        assert self.arbiter.source == SpeedAuthorization.VISION and self.arbiter.lease_epoch == epoch
        assert self.view.phase == 'RUNNING' and self.view.current_vision_id == 2
        self.change(2, False)
        self.hold_zero('manual stop after fault')
        assert self.endpoint.status == VisionEndpoint.STOPPED and not self.endpoint.input_locked
        self.change(2)
        self.until(lambda: self.command[0] > 0, 'QR starts before Vision process exit')
        assert self.arbiter.lease_epoch > epoch
        assert self.endpoint.status == VisionEndpoint.READY and not self.endpoint.input_locked
        assert self.endpoint.generation > locked_generation
        self.crash_vision()
        self.until(lambda: self.command == (0., 0.) and
                   self.arbiter.source == SpeedAuthorization.NONE, 'Vision process exit revokes')
        self.until(lambda: not self.view.available, 'Vision endpoint heartbeat expired after exit')
        self.hold_zero('process exit holds zero')
        for epoch in sorted({row[0] for row in self.wire}):
            sequences = [row[1] for row in self.wire if row[0] == epoch]
            assert sequences and sequences[0] == 1, sequences[:4]
            assert all(a < b for a, b in zip(sequences, sequences[1:])), sequences
        assert all(stamp in self.captures for _, _, stamp, v, w in self.wire if v or w)
        if self.nv12:
            generations = [msg.generation for msg in self.results]
            assert len(set(generations)) == 2, generations
            assert sum(a != b for a, b in zip(generations, generations[1:])) == 1
            assert all(a.seq < b.seq for a, b in zip(self.results, self.results[1:])
                       if a.generation == b.generation)
            for msg in self.results:
                src = self.notices[msg.generation, msg.seq]
                assert msg.vehicle_id == VEHICLE and msg.camera_id == src.camera_id
                assert (msg.width, msg.height, msg.stamp_ns) == (src.width, src.height, src.stamp_ns)
                assert msg.stamp_ns in self.captures and msg.endpoint_id == tag.endpoint_id
                assert msg.vision_id != 2 or all(t.label == 'QR' for t in msg.targets)
            print(f'NV12 verified {len(self.results)} same-frame results across rebuild, privacy, empty and invalid depth')
        print('QR maintained distance, held zero on dropout, re-enabled, then revoked on exit; '
              f'initial authorization {qr_epoch}, {len(self.wire)} vision commands verified', flush=True)


def main():
    rclpy.init()
    bench = Bench()
    try:
        bench.close()
    finally:
        bench.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
