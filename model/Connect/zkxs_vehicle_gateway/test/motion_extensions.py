"""Test fixed routes and deadman control with real executor, gateway and arbiter."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
import json
import os
from pathlib import Path
import subprocess
import time
import uuid

import rclpy
from geometry_msgs.msg import TransformStamped
from nav2_msgs.action import FollowPath, NavigateThroughPoses
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from tf2_ros import TransformBroadcaster

from client import Client
from live_gateway import Simulation, clean_identity, eventually, provision, setup_identity, stop, wait_https


class MotionFixture(Simulation):
    def __init__(self, node):
        super().__init__(node)
        self.cancel_can_finish = True
        self.path_goals = []
        self.through_goals = []
        self.block = False
        self.near = False
        self.scan_live = True
        self.position = 0.
        group = ReentrantCallbackGroup()
        accept = lambda _: CancelResponse.ACCEPT
        self.follow = ActionServer(node, FollowPath, '/follow_path', self.execute_path,
                                   cancel_callback=accept, callback_group=group)
        self.through = ActionServer(node, NavigateThroughPoses, '/navigate_through_poses',
                                    self.execute_through, cancel_callback=accept, callback_group=group)
        self.tf = TransformBroadcaster(node)
        self.cost = node.create_publisher(OccupancyGrid, '/local_costmap/costmap',
                                          QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.scan = node.create_publisher(PointCloud2, '/lidar_odometry/deskewed_scan_points',
                                          qos_profile_sensor_data)
        self.sensors = node.create_timer(.05, self.sample)

    def sample(self):
        stamp = self.node.get_clock().now().to_msg()
        transform = TransformStamped()
        transform.header.stamp, transform.header.frame_id = stamp, 'map'
        transform.child_frame_id = 'base_link'
        transform.transform.rotation.w = 1.
        transform.transform.translation.x = self.position
        self.tf.sendTransform(transform)
        grid = OccupancyGrid()
        grid.header.stamp, grid.header.frame_id = stamp, 'map'
        grid.info.width = grid.info.height = 60
        grid.info.resolution = .05
        grid.info.origin.position.x = grid.info.origin.position.y = -1.5
        grid.info.origin.orientation.w = 1.
        cells = [0] * 3600
        if self.near:
            cells[30 * 60 + 34] = 100
        grid.data = cells
        self.cost.publish(grid)
        if self.scan_live:
            scan = PointCloud2(width=1, height=1, data=[1])
            scan.header.stamp, scan.header.frame_id = stamp, 'map'
            self.scan.publish(scan)

    def execute_path(self, goal):
        self.path_goals.append(goal.request)
        while rclpy.ok() and not self.stopping and goal.is_active:
            if goal.is_cancel_requested:
                goal.canceled()
                return FollowPath.Result()
            if self.block:
                self.block = False
                goal.abort()
                return FollowPath.Result(error_code=FollowPath.Result.NO_VALID_CONTROL,
                                         error_msg='fixture obstacle')
            goal.publish_feedback(FollowPath.Feedback(distance_to_goal=1.5, speed=.15))
            time.sleep(.05)
        if goal.is_active:
            goal.abort()
        return FollowPath.Result()

    def execute_through(self, goal):
        self.through_goals.append(goal.request)
        tick = 0
        while rclpy.ok() and not self.stopping and goal.is_active:
            if goal.is_cancel_requested:
                goal.canceled()
                return NavigateThroughPoses.Result()
            tick += 1
            feedback = NavigateThroughPoses.Feedback(number_of_poses_remaining=1)
            feedback.navigation_time.sec = tick
            goal.publish_feedback(feedback)
            time.sleep(.05)
        if goal.is_active:
            goal.abort()
        return NavigateThroughPoses.Result()


def exercise(client, directory, fixture):
    def pair(role, reset=False):
        ticket = provision(directory, 'motion-' + role, role, client.port, reset)
        fields = ('vehicle_id', 'terminal_id', 'pairing_code')
        return client.request('POST', '/pair', 200, {field: ticket[field] for field in fields})['access_token']

    read = pair('observer')
    write = pair('operator', True)
    lease = {}
    motion_revision = None

    def state():
        return client.request('GET', '/state', 200, token=read)

    def post(uri, status, revision=None, token=write, **fields):
        body = dict(vehicle_id='zkxs-motion-test', request_id=str(uuid.uuid4()),
                    expected_revision=revision or state()['control']['revision'], **lease, **fields)
        return client.request('POST', uri, status, body, token)

    def lease_fields(reply):
        return {key: reply[key] for key in ('lease_id', 'lease_epoch')}

    def renew():
        post('/control/leases/' + lease['lease_id'] + '/renew', 200)

    def start():
        nonlocal motion_revision
        eventually(lambda: state()['safety']['standstill_confirmed'])
        renew()
        motion_revision = state()['control']['revision']
        return post('/teleop/start', 201)['teleop_id']

    def command(session, sequence, status=200):
        return post('/teleop/command', status, motion_revision, teleop_id=session, sequence=str(sequence),
                    linear_x_mps=.12, angular_z_radps=.10)

    def usable_motion():
        session = start()
        for sequence in range(1, 11):
            command(session, sequence)
            time.sleep(.03)
        assert abs(fixture.speeds[-1] - .12) < 1e-7
        return session

    def assert_zero():
        eventually(fixture.locked, 2)
        assert fixture.speeds[-1] == 0.

    eventually(lambda: state()['capabilities']['teleop'])
    assert post('/teleop/start', 403, token=read)['error']['code'] == 'FORBIDDEN'
    assert post('/teleop/start', 409)['error']['code'] == 'LEASE_EXPIRED'
    lease.update(lease_fields(post('/control/leases', 201)))
    time.sleep(.16)
    session = usable_motion()
    command(session, 10)
    assert command(session, 8, 409)['error']['code'] == 'TELEOP_STALE_COMMAND'
    post('/teleop/stop', 200, teleop_id=session)
    assert_zero()
    assert command(session, 11, 409)['error']['code'] == 'TELEOP_INACTIVE'

    renew()
    session = usable_motion()
    for _ in range(5):
        command(session, 10, (200, 409))
        time.sleep(.05)
    assert_zero()
    assert command(session, 11, 409)['error']['code'] == 'TELEOP_INACTIVE'
    session = usable_motion()
    fixture.near = True
    assert_zero()
    eventually(lambda: post('/teleop/start', (409, 503))['error']['code'] == 'TELEOP_BLOCKED')
    fixture.near = False
    time.sleep(.1)

    renew()
    session = usable_motion()
    fixture.scan_live = False
    for sequence in range(11, 30):
        outcome = command(session, sequence, (200, 409))
        if 'error' in outcome:
            assert outcome['error']['code'] in {'TELEOP_BLOCKED', 'TELEOP_INACTIVE'}
            break
        time.sleep(.04)
    assert_zero()
    assert post('/teleop/start', 409)['error']['code'] == 'TELEOP_BLOCKED'
    fixture.scan_live = True
    time.sleep(.1)

    renew()
    session = usable_motion()
    fixture.estop = True
    assert_zero()
    eventually(lambda: state()['safety']['estop_latched'])
    fixture.estop = False
    eventually(lambda: state()['safety']['estop_active'] is False)
    post('/safety/estop/reset', 200, state()['safety']['revision'])
    time.sleep(.2)
    session = usable_motion()
    post('/control/leases/' + lease['lease_id'] + '/release', 200)
    assert_zero()
    assert command(session, 11, 409)['error']['code'] == 'LEASE_EXPIRED'
    lease.clear()
    lease.update(lease_fields(post('/control/leases', 201)))
    time.sleep(.2)
    session = usable_motion()
    expires = time.monotonic() + 3.4
    for sequence in range(11, 100):
        if time.monotonic() >= expires:
            raise AssertionError('Active commands failed to expire with the lease')
        outcome = command(session, sequence, (200, 409))
        if 'error' in outcome:
            assert outcome['error']['code'] == 'LEASE_EXPIRED'
            break
        time.sleep(.04)
    assert_zero()
    lease.clear()
    lease.update(lease_fields(post('/control/leases', 201)))
    time.sleep(.2)
    print('PASS teleop: authentication, motion, release, expired lease, deadman, replay, obstacle, stale scan and estop', flush=True)

    binding = state()['localization']['binding']
    route = [dict(x_m=x, y_m=0., yaw_rad=yaw) for x, yaw in [(0., 0.), (.6, 0.), (1.2, .2)]]

    def task(path, check):
        return eventually(lambda: t if check(t := client.request('GET', path, 200, token=read)['task']) else None)

    submitted = post('/tasks', 202, type='follow_path', binding=binding, path=route)['task']
    path = '/tasks/' + submitted['task_id']
    assert submitted['path'] == route and submitted['type'] == 'follow_path'
    current = task(path, lambda t: bool(t['feedback']))
    assert current['feedback']['speed_mps'] > 0
    fixture.position = .32
    time.sleep(.3)
    fixture.block = True
    current = task(path, lambda t: t['status'] == 'BLOCKED' and t['resume_allowed'])
    assert current['error']['details']['nav2_error_code'] == FollowPath.Result.NO_VALID_CONTROL
    assert_zero()
    resumed = post(path + '/resume', 202, current['revision'])['task']
    assert resumed['task_id'] == submitted['task_id'] and resumed['execution_epoch'] == '2'
    eventually(lambda: len(fixture.path_goals) == 2)
    poses = fixture.path_goals[-1].path.poses
    assert abs(poses[0].pose.position.x - .32) < .05
    assert abs(poses[-1].pose.orientation.z - .0998) < .002
    current = task(path, lambda t: t['status'] == 'RUNNING')
    post(path + '/cancel', 202, current['revision'])
    task(path, lambda t: t['status'] == 'CANCELED')

    renew()
    stale = post('/tasks', 202, type='follow_path', binding=binding, path=route)['task']
    path = '/tasks/' + stale['task_id']
    task(path, lambda t: t['status'] == 'RUNNING')
    fixture.block = True
    task(path, lambda t: t['status'] == 'BLOCKED')
    fixture.binding.version = '10'
    fixture.binding.coordinate_epoch = 2
    current = task(path, lambda t: t['status'] == 'FAILED')
    assert current['error']['code'] == 'MAP_BINDING_MISMATCH'
    assert post(path + '/resume', 409, current['revision'])['error']['code'] == 'MAP_BINDING_MISMATCH'
    binding = state()['localization']['binding']

    renew()
    ordered = post('/tasks', 202, type='navigate_through_poses', binding=binding, goals=route)['task']
    path = '/tasks/' + ordered['task_id']
    current = task(path, lambda t: t['feedback'] and t['feedback']['remaining_poses'] == 1)
    assert [pose.pose.position.x for pose in fixture.through_goals[-1].poses] == [0., .6, 1.2]
    post(path + '/cancel', 202, current['revision'])
    task(path, lambda t: t['status'] == 'CANCELED')
    print('PASS fixed path: Nav2 Goal shape, feedback, blocked, fresh progress, suffix, cancel and stale binding; '
          'ordered waypoint action regression', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory', required=True, type=Path)
    parser.add_argument('--port', default=18464, type=int)
    args = parser.parse_args()
    assert args.directory.is_absolute()
    assert os.environ.get('ROS_DOMAIN_ID') == '197'
    assert os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
    args.directory.mkdir(mode=0o700)
    root = args.directory
    identity = root / 'identity'
    with ExitStack() as cleanup:
        pin = setup_identity(identity, '127.0.0.1')
        cleanup.callback(clean_identity, identity)
        log = cleanup.enter_context((root / 'process.log').open('w'))

        def launch(package, file, **parameters):
            command = ['ros2', 'launch', package, file]
            if parameters:
                path = root / (package + '.yaml')
                path.write_text(json.dumps({package: {'ros__parameters': parameters}}))
                command.append('params_file:=' + str(path))
            process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            cleanup.callback(stop, process)

        rclpy.init()
        cleanup.callback(rclpy.try_shutdown)
        node = rclpy.create_node('motion_extension_fixture')
        cleanup.callback(node.destroy_node)
        fixture = MotionFixture(node)
        executor = MultiThreadedExecutor(num_threads=6)
        executor.add_node(node)
        worker = cleanup.enter_context(ThreadPoolExecutor(1))
        cleanup.callback(executor.shutdown, timeout_sec=3)
        cleanup.callback(setattr, fixture, 'stopping', True)
        worker.submit(executor.spin)
        launch('zkxs_velocity_arbiter', 'velocity_arbiter.launch.py')
        launch('zkxs_task_executor', 'task_executor.launch.py', vehicle_id='zkxs-motion-test',
               state_file=str(root / 'task.cbor'), enable_teleop=True, enable_follow_path=True)
        launch('zkxs_vehicle_gateway', 'gateway.launch.py', vehicle_id='zkxs-motion-test',
               identity_directory=str(identity), port=args.port, bind_addresses=['127.0.0.1'],
               enable_follow_path=True)
        client = Client(args.port, pin)
        wait_https(client)
        exercise(client, identity, fixture)


if __name__ == '__main__':
    main()
