"""Test fixed routes and deadman control with real executor, gateway and arbiter."""

import itertools
import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, closing
import json
import os
from pathlib import Path
import subprocess
import time
import uuid

import rclpy
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav2_msgs.action import FollowPath, NavigateThroughPoses
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from tf2_ros import TransformBroadcaster
from std_msgs.msg import UInt8
from aether_velocity_arbiter.msg import ArbiterStatus, AuthorizedTwist, SpeedAuthorization

from client import Client, Connection
from live_gateway import Simulation, clean_identity, eventually, fixture_session, setup_identity, stop, wait_https


class MotionFixture(Simulation):
    def __init__(self, node):
        super().__init__(node)
        self.chassis = dict(chassis_type='diff_t', control_modes=['steering'], driver_instance=1)
        self.cancel_can_finish = True
        self.path_goals = []
        self.through_goals = []
        self.block = False
        self.position = 0.
        group = ReentrantCallbackGroup()
        accept = lambda _: CancelResponse.ACCEPT
        self.follow = ActionServer(node, FollowPath, '/follow_path', self.execute_path,
                                   cancel_callback=accept, callback_group=group)
        self.through = ActionServer(node, NavigateThroughPoses, '/navigate_through_poses',
                                    self.execute_through, cancel_callback=accept, callback_group=group)
        self.tf = TransformBroadcaster(node)
        self.sensors = node.create_timer(.05, self.sample)

    def sample(self):
        stamp = self.node.get_clock().now().to_msg()
        transform = TransformStamped()
        transform.header.stamp, transform.header.frame_id = stamp, 'map'
        transform.child_frame_id = 'base_link'
        transform.transform.rotation.w = 1.
        transform.transform.translation.x = self.position
        self.tf.sendTransform(transform)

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


def exercise(client, directory, fixture, motion_connection, case):
    def pair(role, reset=False):
        return fixture_session(directory, client, 'motion-' + role, role, reset)['access_token']

    read = pair('observer')
    write = pair('operator', True)
    lease = {}
    motion_revision = None
    arbiter_status = []
    velocities = []
    command_times = []
    node = fixture.node
    node.create_subscription(ArbiterStatus, '/control/arbiter_status', arbiter_status.append, 10)
    node.create_subscription(TwistStamped, '/control/cmd_vel',
                             lambda msg: velocities.append((msg.twist.linear.x, msg.twist.angular.z)), 10)
    vision = node.create_publisher(AuthorizedTwist, '/vision/cmd_vel', 10)
    old_teleop = node.create_publisher(AuthorizedTwist, '/teleop/cmd_vel', 10)

    def competing_commands(epoch, sequence, replay_teleop=False):
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = .08
        fixture.pubs['nav'].publish(msg)
        wire = AuthorizedTwist(lease_epoch=epoch, seq=sequence, deadman=True, command=msg)
        vision.publish(wire)
        if replay_teleop:
            old_teleop.publish(wire)

    def state():
        return client.request('GET', '/state', 200, token=read)

    def post(uri, status, revision=None, token=write, **fields):
        body = dict(vehicle_id='aether-motion-test', request_id=str(uuid.uuid4()),
                    expected_revision=revision or state()['control']['revision'], **lease, **fields)
        if uri.startswith('/teleop/'):
            # Reuse pinned TLS as the App does. Fresh handshakes can consume the command TTL.
            motion_connection.request('POST', '/api/v1' + uri, json.dumps(body), {
                'Content-Type': 'application/json', 'Authorization': 'Bearer ' + token})
            reply = motion_connection.getresponse()
            data = json.load(reply)
            assert reply.status in (status if isinstance(status, tuple) else (status,)), (
                uri, status, reply.status, data.get('error', {}).get('code'))
            return data
        return client.request('POST', uri, status, body, token)

    def lease_fields(reply):
        return {key: reply[key] for key in ('lease_id', 'lease_epoch')}

    renewals = itertools.count(1)
    def renew():
        post('/control/leases/' + lease['lease_id'] + '/renew', 200, renew_seq=str(next(renewals)))

    def start(mode='steering'):
        nonlocal motion_revision
        eventually(lambda: state()['safety']['standstill_confirmed'])
        renew()
        motion_revision = state()['control']['revision']
        result = post('/teleop/start', 201, control_mode=mode)
        assert result['ttl_ms'] == 200
        assert set(result) == {'vehicle_id', 'teleop_id', 'ttl_ms'}
        return result['teleop_id']

    def command(session, sequence, status=200):
        sent = time.monotonic()
        try:
            return post('/teleop/command', status, motion_revision, teleop_id=session, sequence=str(sequence),
                        linear_x_mps=.12, linear_y_mps=0., angular_z_radps=.10)
        except AssertionError as error:
            samples = [(sample.lease_epoch, sample.source, sample.state, sample.reason)
                       for sample in arbiter_status[-20:]]
            raise AssertionError((sequence, command_times[-8:], samples)) from error
        finally:
            command_times.append((sequence, round(sent, 3), round(time.monotonic() - sent, 3)))

    def usable_motion():
        session = start()
        for sequence in range(1, 80):
            command(session, sequence)
            if velocities and velocities[-1] == (.12, .10):
                return session, sequence
            time.sleep(.008)
        raise AssertionError('The authorized joystick never reached the arbiter output')

    def assert_zero():
        eventually(lambda: velocities and velocities[-1] == (0., 0.), 2)

    def verify_modes():
        modes, twists = [], []
        node.create_subscription(UInt8, '/chassis/control_mode', lambda m: modes.append(m.data), 10)
        node.create_subscription(TwistStamped, '/control/cmd_vel',
                                 lambda m: twists.append((m.twist.linear.x, m.twist.linear.y,
                                                          m.twist.angular.z)), 10)

        def capabilities(kind, supported):
            def matches():
                cap = state()['capabilities']
                return (cap['chassis_type'] == kind and cap['control_modes'] == supported and
                        cap['teleop'] == bool(supported))
            eventually(matches)

        def frame(session, seq, status, **values):
            return post('/teleop/command', status, motion_revision, teleop_id=session,
                        sequence=str(seq), **values)

        def move(mode, target):
            session = start(mode)
            for seq in range(1, 80):
                frame(session, seq, 200, linear_x_mps=target[0], linear_y_mps=target[1],
                      angular_z_radps=target[2])
                if twists and twists[-1] == target:
                    return session
                time.sleep(.01)
            raise AssertionError(('no matching output', mode, twists[-5:]))

        def locked():
            eventually(lambda: twists and twists[-1] == (0., 0., 0.) and
                       arbiter_status[-1].source == SpeedAuthorization.NONE)

        capabilities('diff_t', ['steering'])
        fixture.chassis['board_feedback'] = False
        capabilities('', [])
        invalid = state()
        assert invalid['health']['drive'] == 'UNKNOWN'
        assert invalid['safety']['drive_mode'] is None
        assert invalid['safety']['standstill_confirmed'] is None
        assert invalid['safety']['drive_feedback_fresh'] is False
        fixture.chassis['board_feedback'] = True
        capabilities('diff_t', ['steering'])
        eventually(lambda: node.count_publishers('/chassis/control_mode'))
        lease.update(lease_fields(post('/control/leases', 201)))
        time.sleep(.18)
        post('/teleop/start', 422)
        post('/teleop/start', 422, control_mode='crab')
        post('/teleop/start', 422, control_mode='pivot')
        session = start()
        frame(session, 1, 422, linear_x_mps=.1, angular_z_radps=0.)
        frame(session, 1, 422, linear_x_mps=.1, linear_y_mps=False, angular_z_radps=0.)
        frame(session, 1, 422, linear_x_mps=0., linear_y_mps=0., angular_z_radps=.1,
              control_mode='pivot')
        post('/teleop/start', 409, motion_revision, control_mode='steering')
        post('/teleop/stop', 200, motion_revision, teleop_id=session)
        locked()
        session = move('steering', (0., 0., -.8))
        frame(session, 100, 200, linear_x_mps=.1, linear_y_mps=.1, angular_z_radps=.2)
        fixture.chassis = dict(fixture.chassis, driver_instance=2)
        locked()
        assert frame(session, 100, 409, linear_x_mps=0., linear_y_mps=0.,
                     angular_z_radps=.1)['error']['code'] == 'TELEOP_INACTIVE'
        assert modes == [0, 0], modes
        fixture.drive_enabled = False
        capabilities('', [])
        # Missing board evidence cannot identify even a supported 4WD mode.
        fixture.chassis = dict(chassis_type='4WD', control_modes=['crab'], driver_instance=3,
                               board_feedback=False)
        fixture.drive_enabled = True
        eventually(lambda: arbiter_status and arbiter_status[-1].health_fresh and
                   not arbiter_status[-1].drive_healthy)
        capabilities('', [])
        post('/teleop/start', 503, control_mode='crab')
        fixture.chassis['board_feedback'] = True
        capabilities('4WD', ['crab'])
        # Protocol-only fixture, independent of the MINI profile below.
        fixture.chassis = dict(chassis_type='new_platform', control_modes=['crab'], driver_instance=3)
        capabilities('new_platform', ['crab'])
        for kind, reported in [('4WD', ['crab', 'crab']), ('new_platform', ['crab', 'bogus']), ('diff_t', [])]:
            fixture.chassis = dict(chassis_type=kind, control_modes=reported, driver_instance=3)
            time.sleep(.15)
            capabilities(kind, [])
            post('/teleop/start', 503, control_mode='crab')
        fixture.chassis = dict(chassis_type='ACK', control_modes=['steering'], driver_instance=4)
        capabilities('ACK', ['steering'])
        session = move('steering', (0., 0., .1))
        post('/teleop/stop', 200, motion_revision, teleop_id=session)
        locked()
        fixture.chassis = dict(chassis_type='omni', control_modes=['crab'], driver_instance=5)
        capabilities('omni', ['crab'])
        session = move('crab', (.1, -.2, .2))
        frame(session, 100, 200, linear_x_mps=0., linear_y_mps=.1, angular_z_radps=.2)
        assert modes == [0, 0, 0, 1], modes
        fixture.chassis = dict(fixture.chassis, control_modes=['steering'])
        locked()
        capabilities('omni', ['steering'])
        renew()
        fixture.chassis = dict(chassis_type='4WD', control_modes=['steering', 'pivot'],
                               driver_instance=6, board_feedback=True, board_online=True,
                               state_fresh=True, standstill_valid=True, mode_valid=True,
                               automatic_mode=True, remote_estop_valid=True,
                               body_estop_config_known=True, chassis_fault_valid=True)
        capabilities('4WD', ['steering', 'pivot'])
        post('/teleop/start', 422, control_mode='crab')
        session = move('steering', (0., 0., .1))
        post('/teleop/stop', 200, motion_revision, teleop_id=session)
        locked()
        session = move('pivot', (0., 0., -.1))
        frame(session, 100, 200, linear_x_mps=.1, linear_y_mps=0., angular_z_radps=.1)
        assert modes == [0, 0, 0, 1, 0, 2], modes
        fixture.chassis = dict(fixture.chassis, driver_instance=7)
        locked()
        assert frame(session, 101, 409, linear_x_mps=0., linear_y_mps=0.,
                     angular_z_radps=.1)['error']['code'] == 'TELEOP_INACTIVE'
        fixture.chassis = dict(fixture.chassis, state_fresh=False)
        capabilities('', [])
        post('/control/leases/' + lease['lease_id'] + '/release', 200)
        print('PASS three-axis forwarding, start-only mode, stale driver, restart revoke, 4WD subset, '
              'Ackermann, simulated omni lateral and capability change, modes', modes)

    def verify_arbitration():
        eventually(lambda: state()['capabilities']['teleop'])
        eventually(lambda: vision.get_subscription_count() and old_teleop.get_subscription_count()
                   and fixture.pubs['nav'].get_subscription_count())
        assert not node.get_publishers_info_by_topic('/local_costmap/costmap')
        assert not node.get_publishers_info_by_topic('/lidar_odometry/deskewed_scan_points')
        assert post('/teleop/start', 403, token=read)['error']['code'] == 'FORBIDDEN'
        assert post('/teleop/start', 409)['error']['code'] == 'LEASE_EXPIRED'
        lease.update(lease_fields(post('/control/leases', 201)))
        time.sleep(.16)
        session, sequence = usable_motion()
        granted = eventually(lambda: arbiter_status[-1] if arbiter_status and
                             arbiter_status[-1].source == SpeedAuthorization.TELEOP and
                             arbiter_status[-1].state == ArbiterStatus.DRIVING else None)
        mark = len(velocities)
        for sequence in range(sequence + 1, sequence + 4):
            competing_commands(granted.lease_epoch, sequence)
            command(session, sequence)
            time.sleep(.008)
        command(session, sequence)
        assert command(session, sequence - 1, 409)['error']['code'] == 'TELEOP_STALE_COMMAND'
        assert velocities[mark:] and all(twist == (.12, .10) for twist in velocities[mark:])
        post('/teleop/stop', 200, motion_revision, teleop_id=session)
        assert_zero()
        locked = eventually(lambda: arbiter_status[-1] if arbiter_status and
                             arbiter_status[-1].source == SpeedAuthorization.NONE and
                             arbiter_status[-1].lease_epoch > granted.lease_epoch else None)
        assert locked.state == ArbiterStatus.LOCKED
        mark = len(velocities)
        for replay in range(sequence + 1, sequence + 6):
            competing_commands(granted.lease_epoch, replay, replay_teleop=True)
            time.sleep(.03)
        replay_samples = velocities[mark:]
        assert replay_samples and all(twist == (0., 0.) for twist in replay_samples)
        print(f'PASS three-source contention: TELEOP epoch {granted.lease_epoch}; NONE epoch {locked.lease_epoch}; '
              f'all {len(replay_samples)} replay-window outputs were linear/angular zero', flush=True)
        assert command(session, sequence + 6, 409)['error']['code'] == 'TELEOP_INACTIVE'

    def verify_teleop_watchdogs():
        renew()
        session, sequence = usable_motion()
        for _ in range(5):
            command(session, sequence, (200, 409))
            time.sleep(.05)
        assert_zero()
        assert command(session, sequence + 1, 409)['error']['code'] == 'TELEOP_INACTIVE'

        renew()
        usable_motion()
        fixture.estop = True
        assert_zero()
        eventually(lambda: state()['safety']['estop_latched'])
        fixture.estop = False
        eventually(lambda: state()['safety']['estop_active'] is False)
        post('/safety/estop/reset', 200, state()['safety']['revision'])
        time.sleep(.2)
        session, sequence = usable_motion()
        post('/control/leases/' + lease['lease_id'] + '/release', 200)
        assert_zero()
        assert command(session, sequence + 1, 409)['error']['code'] == 'LEASE_EXPIRED'
        lease.clear()
        lease.update(lease_fields(post('/control/leases', 201)))
        time.sleep(.2)
        session, sequence = usable_motion()
        expires = time.monotonic() + 3.4
        while time.monotonic() < expires:
            sequence += 1
            outcome = command(session, sequence, (200, 409))
            if 'error' in outcome:
                assert outcome['error']['code'] == 'LEASE_EXPIRED'
                break
            time.sleep(.015)
        else:
            raise AssertionError('Active commands failed to expire with the lease')
        assert_zero()
        lease.clear()
        lease.update(lease_fields(post('/control/leases', 201)))
        time.sleep(.2)
        print('PASS teleop watchdogs: command timeout on repeated sequence, estop/reset, '
              'lease release and lease expiry lock zero', flush=True)

    if case == 'modes':
        verify_modes()
        return
    if case in ('navigation', 'watchdogs'):
        lease.update(lease_fields(post('/control/leases', 201)))
        time.sleep(.16)
    else:
        verify_arbitration()
    if case in ('all', 'watchdogs'):
        verify_teleop_watchdogs()
    if case in ('arbitration', 'watchdogs'):
        post('/control/leases/' + lease['lease_id'] + '/release', 200)
        return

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
    parser.add_argument('--case', default='all', choices=('all', 'arbitration', 'watchdogs', 'navigation', 'modes'))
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
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(node)
        worker = cleanup.enter_context(ThreadPoolExecutor(1))
        cleanup.callback(executor.shutdown, timeout_sec=3)
        cleanup.callback(setattr, fixture, 'stopping', True)
        worker.submit(executor.spin)
        launch('aether_velocity_arbiter', 'velocity_arbiter.launch.py')
        launch('aether_task_executor', 'task_executor.launch.py', vehicle_id='aether-motion-test',
               state_file=str(root / 'task.cbor'), enable_teleop=True, enable_follow_path=True)
        launch('aether_vehicle_gateway', 'gateway.launch.py', vehicle_id='aether-motion-test',
               identity_directory=str(identity), port=args.port, bind_addresses=['127.0.0.1'],
               enable_follow_path=True)
        client = Client(args.port, pin)
        wait_https(client)
        motion_connection = cleanup.enter_context(closing(Connection(client.host, client.port, client.fingerprint)))
        exercise(client, identity, fixture, motion_connection, args.case)


if __name__ == '__main__':
    main()
