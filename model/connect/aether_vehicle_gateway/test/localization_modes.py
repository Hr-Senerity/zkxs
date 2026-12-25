"""Exercise remote map modes on real MOLA, grid, Nav2 and isolated synthetic IO."""

import argparse
from contextlib import ExitStack
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time
import uuid

import rclpy
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from std_srvs.srv import Trigger
import yaml

from client import Client, EventStream
from live_gateway import clean_identity, fixture_session, setup_identity, stop, wait_https
from map_bundle_transfer import transfer


def archive_digest(bundle):
    hashes = {}
    offset = 0
    for name in ('manifest.json', 'mola.mm', 'mola.simplemap', 'map.yaml', 'map.pgm'):
        size = int.from_bytes(bundle[offset:offset + 8], 'big')
        data = bundle[offset + 8:offset + 8 + size]
        assert size == len(data)
        offset += 8 + size
        if name == 'manifest.json':
            manifest = json.loads(data)
        else:
            hashes[name] = hashlib.sha256(data).hexdigest()
    assert offset == len(bundle) and manifest['sha256'] == hashes
    material = json.dumps(['zkxs-map-coordinate-v1', manifest['frame_id'], hashes],
                          sort_keys=True, separators=(',', ':'))
    return hashlib.sha256(material.encode()).hexdigest()


def exercise(base, node, client, identity, vehicle, map_root, dynamic_grid=False):
    token = fixture_session(identity, client, 'localization-mode-test', 'operator')['access_token']
    wall = (1.525, 0.025, 0.25)
    scan_points = [wall]
    if dynamic_grid:
        publisher = node.create_publisher(PointCloud2, '/fixture/grid_scan', qos_profile_sensor_data)

        def publish_grid_scan():
            # Use the real deskew timestamp so the grid still has to resolve stamped sensor TF.
            sample = base.latest.get('/lidar_odometry/deskewed_scan_points')
            if sample:
                header = Header(stamp=sample.header.stamp, frame_id='map')
                publisher.publish(create_cloud_xyz32(header, scan_points))

        node.create_timer(.05, publish_grid_scan)

    def state():
        return client.request('GET', '/state', 200, token=token)

    def post(path, status, **fields):
        body = {'vehicle_id': vehicle, 'request_id': str(uuid.uuid4()),
                'expected_revision': state()['control']['revision'], **fields}
        return client.request('POST', path, status, body, token)

    def await_value(check, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            base.spin()
            if result := check():
                return result
            time.sleep(.02)
        raise AssertionError('Timed out waiting for isolated mode or navigation')

    await_value(lambda: state()['capabilities']['localization_mode_control'], 25)
    await_value(lambda: state()['safety']['standstill_confirmed'], 10)

    def job(path, stage, **fields):
        lease = post('/control/leases', 201)
        lease_fields = {k: lease[k] for k in ('lease_id', 'lease_epoch')}
        try:
            accepted = post(path, 202, **lease_fields, **fields)['job']
        finally:
            def released():
                reply = post('/control/leases/' + lease['lease_id'] + '/release', (200, 409), **lease_fields)
                return 'error' not in reply or reply['error']['code'] == 'LEASE_EXPIRED'
            await_value(released, 5)

        def complete():
            item = client.request('GET', '/jobs/' + accepted['job_id'], 200, token=token)['job']
            if item['status'] == 'FAILED':
                raise AssertionError((item['type'], item['stage'], item['error']['code']))
            return item if item['status'] == 'SUCCEEDED' else None

        result = await_value(complete, 50)
        assert result['stage'] == stage, (result['stage'], stage)
        return result

    def change(mode, stage='COMPLETE', **fields):
        item = job('/localization/mode', stage, mode=mode, **fields)
        assert item['requested_mode'] == mode
        print('PASS mode ' + mode + ' stage=' + stage, flush=True)
        return item

    def wall_grid(topic='/map', width=None, height=None):
        grid = base.latest.get(topic)
        if not grid:
            return None
        info = grid.info
        if width is not None and (info.width, info.height) != (width, height):
            return None
        assert math.isclose(info.resolution, .05, abs_tol=1e-7)
        origin = info.origin.position
        x = math.floor((wall[0] - origin.x) / .05)
        y = math.floor((wall[1] - origin.y) / .05)
        if 0 <= x < info.width and 0 <= y < info.height and grid.data[y * info.width + x] == 100:
            return info, x, y
        return None

    def log_grid(phase, result):
        info, x, y = result
        print(f'PASS {phase}: {info.width}x{info.height} res={info.resolution:.5f} '
              f'origin={info.origin.position.x:.3f},{info.origin.position.y:.3f} '
              f'wall_cell={x},{y} load_stamp={info.map_load_time.sec}.{info.map_load_time.nanosec:09d}',
              flush=True)

    def preview(result, binding):
        info, x, y = result
        image = client.request('GET', '/map/preview', 200, token=token)
        assert image['binding'] == binding
        assert (image['width_px'], image['height_px']) == (info.width, info.height)
        assert math.isclose(image['resolution_m'], .05, abs_tol=1e-7)
        assert (image['origin']['x_m'], image['origin']['y_m']) == (
            info.origin.position.x, info.origin.position.y)
        print('PASS V1 preview revision=' + image['grid_revision'] +
              f' wall_pixel={x},{info.height - 1 - y} binding=' + json.dumps(binding), flush=True)
        return image['grid_revision']

    def pushed_map(binding):
        with EventStream(client, token, vehicle, path='/map/stream') as stream:
            frame = stream.until(lambda message: message.get('type') == 'map')
            image = frame['data']
            assert frame['vehicle_id'] == image['vehicle_id'] == vehicle
            assert image['binding'] == binding and image['encoding'] == 'occupancy_png8'
            assert image['png_base64'] and int(image['grid_revision']) > 0
            return image

    first = change('mapping')['binding']
    assert first['kind'] == 'localization_session'
    await_value(lambda: state()['mode'] == 'MAPPING' and state()['localization']['ready'], 8)
    assert state()['localization']['method'] == 'MAPLESS'
    if dynamic_grid:
        seeded = await_value(wall_grid, 8)
        log_grid('seeded grid', seeded)
        seeded_revision = preview(seeded, first)
        scan_points.append((-3.525, -2.775, .25))
        grown = await_value(lambda: wall_grid(width=seeded[0].width + 64,
                                              height=seeded[0].height + 64), 10)
        log_grid('negative XY growth', grown)
        assert grown[0].map_load_time == seeded[0].map_load_time
        assert grown[1:] == (seeded[1] + 64, seeded[2] + 64)
        assert state()['localization']['binding'] == first
        log_grid('real Nav2 static layer after growth', await_value(
            lambda: wall_grid('/global_costmap/costmap', grown[0].width, grown[0].height), 15))
        time.sleep(1.1)
        assert preview(grown, first) != seeded_revision
    job('/maps/save', 'COMPLETE', map_id='isolated', version='v1')
    body = transfer(client, token, 'GET', '/maps/isolated/v1/bundle', 200)
    digest = archive_digest(body)
    assert 'map_digest' not in state()['localization']
    print('PASS real map bundle sha256=' + hashlib.sha256(body).hexdigest(), flush=True)
    second = change('localization_session')['binding']
    assert second['localization_session_id'] != first['localization_session_id']
    await_value(lambda: state()['localization']['binding'] == second, 8)
    await_value(lambda: state()['localization']['method'] == 'MAPLESS', 8)
    lease = post('/control/leases', 201)
    lease_fields = {k: lease[k] for k in ('lease_id', 'lease_epoch')}
    incompatible = post('/tasks', 409, **lease_fields, binding=first,
                        type='navigate_to_pose', goal=dict(x_m=.5, y_m=.2, yaw_rad=.1))
    assert incompatible['error']['code'] == 'MAP_BINDING_MISMATCH'
    post('/control/leases/' + lease['lease_id'] + '/release', 200, **lease_fields)
    saved = change('saved_map', 'AWAITING_INITIAL_POSE', map_id='isolated', version='v1')['binding']
    def matches(saved_binding):
        loc = state()['localization']
        return (loc['binding'] == saved_binding and loc.get('map_digest') == digest
                and 'map_digest_revoked' not in loc)

    await_value(lambda: matches(saved), 8)
    assert not state()['localization']['ready']
    assert state()['localization']['method'] is None
    saved_image = pushed_map(saved)
    if dynamic_grid:
        archive = map_root / 'isolated' / 'v1'
        with (archive / 'map.pgm').open('rb') as pgm:
            assert pgm.readline() == b'P5\n'
            width, height = map(int, pgm.readline().split())
        archive_origin = tuple(yaml.safe_load((archive / 'map.yaml').read_text())['origin'][:2])

        def reloaded():
            result = wall_grid(width=width, height=height)
            if result and (result[0].origin.position.x, result[0].origin.position.y) == archive_origin:
                return result

        cropped = await_value(reloaded, 8)
        log_grid('archive crop reloaded', cropped)
        data = base.latest['/map'].data
        known_x, known_y = zip(*((i % width, i // width) for i, cell in enumerate(data)
                                 if cell >= 0))
        for cells, size in ((known_x, width), (known_y, height)):
            lo, hi = min(cells), max(cells)
            margin = math.ceil((hi - lo + 1) / 10)
            assert lo == margin and size - hi - 1 == margin
    job('/localization/initial_pose', 'COMPLETE', binding=saved, pose=dict(x_m=0., y_m=0., yaw_rad=0.))
    await_value(lambda: state()['health']['navigation'] == 'READY', 15)
    relocalized = state()['localization']['binding']
    assert relocalized['coordinate_epoch'] != saved['coordinate_epoch']
    relocalized_image = pushed_map(relocalized)
    assert relocalized_image['png_base64'] == saved_image['png_base64']
    assert int(relocalized_image['grid_revision']) > int(saved_image['grid_revision'])
    assert state()['localization']['method'] == 'SLAM'
    assert state()['localization']['confidence'] is None and state()['localization']['rtk_mode'] is None
    print('PASS saved-map explicit initial pose and real navigation readiness', flush=True)
    third = change('mapping')['binding']
    assert third != second and third != first
    await_value(lambda: state()['localization']['binding'] == third, 8)
    assert 'map_digest' not in state()['localization']
    # Move only this test's generated archive aside to exercise a fresh installation via HTTPS.
    (map_root / 'isolated' / 'v1').rename(map_root.parent / 'original-test-archive')
    path = '/maps/isolated/v1/bundle'
    transfer(client, token, 'PUT', '/maps/isolated/v2/bundle', 422, body, 'MAP_BUNDLE_INVALID')
    transfer(client, token, 'PUT', path, 422, body[:-1] + bytes([body[-1] ^ 1]), 'MAP_BUNDLE_INVALID')
    assert transfer(client, token, 'PUT', path, 201, body)['status'] == 'IMPORTED'
    assert 'map_digest' not in state()['localization']
    imported = change('saved_map', 'AWAITING_INITIAL_POSE', map_id='isolated', version='v1')['binding']
    assert imported['coordinate_epoch'] != saved['coordinate_epoch']
    await_value(lambda: matches(imported), 8)
    print('PASS verified archive exported, reimported and activated: map_digest=' + digest, flush=True)
    # An engineer replacing the grid through its native service must invalidate the old attestation.
    pause = node.create_client(Trigger, '/aether_mola_grid/pause_map')
    assert pause.wait_for_service(timeout_sec=5)
    replaced = pause.call_async(Trigger.Request())
    await_value(replaced.done, 8)
    assert replaced.result().success
    def replaced_grid():
        loc = state()['localization']
        return (loc['binding'] == imported and 'map_digest' not in loc
                and loc.get('map_digest_revoked') is True)
    await_value(replaced_grid, 8)
    time.sleep(0.75)
    assert replaced_grid()
    print('PASS independent grid replacement explicitly revoked the same binding digest', flush=True)
    change('disabled')
    await_value(lambda: state()['mode'] == 'STANDBY' and state()['localization']['binding'] is None, 8)
    assert state()['health']['navigation'] == 'UNAVAILABLE'
    assert 'map_digest' not in state()['localization']
    assert 'map_digest_revoked' not in state()['localization']
    with EventStream(client, token, vehicle, path='/map/stream') as stream:
        signal = stream.until(lambda message: message.get('type') != 'heartbeat')
        assert signal == {'type': 'invalidate', 'vehicle_id': vehicle}
    print('PASS disable clears active binding and readiness', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory', required=True, type=Path)
    parser.add_argument('--rig-path', type=Path)
    parser.add_argument('--bind', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=18466)
    parser.add_argument('--vehicle', default='aether-modes-test')
    parser.add_argument('--serve-s', type=int, default=0)
    parser.add_argument('--fixture-map', type=Path)
    parser.add_argument('--archive-only', action='store_true')
    parser.add_argument('--dynamic-grid', action='store_true',
                        help='verify resize and crop with controlled grid input in the static rig')
    parser.add_argument('--resume-fixture', action='store_true')
    parser.add_argument('--p1-11', action='store_true')
    parser.add_argument('--stable-localization', action='store_true')
    parser.add_argument('--fleet-session')
    parser.add_argument('--fleet-publisher')
    parser.add_argument('--fleet-reader', action='append', default=[])
    args = parser.parse_args()
    assert args.directory.is_absolute()
    assert os.environ.get('ROS_DOMAIN_ID') in {'195', '196', '197', '198', '199'}
    assert os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
    if args.p1_11 and (not args.serve_s or args.archive_only or
                       not args.vehicle.startswith('aether-p1-11-')):
        parser.error('P1-11 serial IO requires the isolated serving options')
    if args.stable_localization and (not args.p1_11 or args.fixture_map):
        parser.error('Stable localization requires P1-11 with no archive bootstrap')
    if args.dynamic_grid and (args.serve_s or args.archive_only):
        parser.error('Dynamic grid checks require the isolated localization test')
    fleet = {}
    if args.fleet_session or args.fleet_publisher or args.fleet_reader:
        if not args.p1_11 or not (args.fleet_session and args.fleet_publisher and args.fleet_reader):
            parser.error('Fleet mode requires the P1-11 fixture and explicit session, writer and readers')
        if args.fleet_publisher in args.fleet_reader:
            parser.error('Fleet writer and readers must have independent terminal identities')
        fleet = dict(fleet_session_id=args.fleet_session, fleet_view_publisher=args.fleet_publisher,
                     fleet_view_readers=args.fleet_reader, enable_fleet_follow=True)
    if not args.archive_only:
        if args.rig_path is None:
            parser.error('--rig-path is required for the real MOLA and Nav2 fixture')
        sys.path.insert(0, str(args.rig_path))
        from rig import Rig
        # The rig adds its source checkout to sys.path. Keep this fixture's sibling modules first.
        sys.path.insert(0, str(Path(__file__).resolve().parent))
    elif args.serve_s <= 0:
        parser.error('--archive-only requires a finite --serve-s duration')

    os.umask(0o077)
    directory = args.directory
    if args.resume_fixture:
        if not args.serve_s or not directory.is_dir() or directory.is_symlink() or args.fixture_map:
            parser.error('Resume requires an existing isolated serve directory and identity')
    else:
        directory.mkdir(mode=0o700)
    map_root = directory / 'maps'
    if args.fixture_map:
        shutil.copytree(args.fixture_map, map_root / args.fixture_map.parent.name / args.fixture_map.name)
    identity = directory / 'identity'
    stopping = False

    def stop_requested(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, stop_requested)
    signal.signal(signal.SIGINT, stop_requested)
    with ExitStack() as cleanup:
        if args.resume_fixture:
            pin = (directory / 'fingerprint').read_text().strip()
            old_log = directory / 'process.log'
            if old_log.exists():
                old_log.rename(directory / f'process-before-restart-{time.time_ns()}.log')
        else:
            pin = setup_identity(identity, args.bind)
            (directory / 'fingerprint').write_text(pin + '\n')
        cleanup.callback(clean_identity, identity)
        log = cleanup.enter_context((directory / 'process.log').open('w'))
        children = []

        def spawn(command, name):
            env = dict(os.environ, ROS_LOG_DIR=str(directory / ('ros-' + name)))
            child = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT,
                                     start_new_session=True)
            children.append(child)
            cleanup.callback(stop, child)

        def launch(package, file, *parameters):
            if file == 'navigation.launch.py':
                entry = Path('model/launch/track_launch/robot_core/launch/function') / file
                command = ['ros2', 'launch', str(entry.resolve()), *parameters]
            else:
                command = ['ros2', 'launch', package, file, *parameters]
            spawn(command, file)

        def config(package, **params):
            path = directory / (package + '.yaml')
            path.write_text(yaml.safe_dump({package: {'ros__parameters': params}}))
            return 'params_file:=' + str(path)

        def gateway(enable_motion):
            launch('aether_vehicle_gateway', 'gateway.launch.py', config('aether_vehicle_gateway',
                   vehicle_id=args.vehicle, bind_addresses=list(dict.fromkeys(['127.0.0.1', args.bind])),
                   port=args.port, identity_directory=str(identity), map_root=str(map_root),
                   enable_map_management=enable_motion, enable_map_bundle_transfer=True,
                   enable_follow_path=enable_motion, enable_media_preview=args.p1_11, **fleet))
            client = Client(args.port, pin)
            wait_https(client, lambda: stopping)
            if not stopping:
                print(f'HTTPS_READY vehicle={args.vehicle} port={args.port}', flush=True)
            return client

        if args.archive_only:
            gateway(False)
            deadline = time.monotonic() + args.serve_s
            while not stopping and time.monotonic() < deadline:
                if children[0].poll() is not None:
                    raise RuntimeError('Archive-only gateway stopped')
                time.sleep(.1)
            return

        rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
        cleanup.callback(rclpy.try_shutdown)
        node = rclpy.create_node('isolated_synthetic_mapping_io')
        cleanup.callback(node.destroy_node)
        base = Rig(node)
        base.scene = base.scene[::3].copy()

        class DriveControls:
            def publish(self, sample):
                sample.emergency_stop = (directory / 'fixture-estop').exists()
                if not (directory / 'fixture-drive-off').exists():
                    drive.publish(sample)

        drive = base.drive
        if args.p1_11:
            from p1_11_io import FullIo, initialize_map
            from track_p1 import MODEL, RADIUS, TRACK
            io = FullIo(node, base, directory)
            cleanup.callback(io.close)
            parameters = config('track_sdk', serial_device=str(io.board.path), model_code=MODEL,
                                wheel_radius_m=RADIUS, wheel_track_m=TRACK, body_estop_configured=1)
            spawn(['ros2', 'run', 'track_sdk', 'track_sdk_node', '--ros-args',
                  '--params-file', parameters.split(':=', 1)[1],
                  '-r', '/odom:=/fixture/serial_odom', '-r', '/tf:=/fixture/serial_tf'], 'serial')
        else:
            base.drive = DriveControls()
        navigation_parameters = ['map_topic:=/map']
        if args.serve_s:
            function = Path('model/launch/track_launch/robot_core/config/function')
            nav = yaml.safe_load((function / 'nav2.yaml').read_text())
            local = nav['local_costmap']['local_costmap']['ros__parameters']['obstacle_layer']
            local['observation_sources'] += ' fixture_blocker'
            local['footprint_clearing_enabled'] = False
            local['fixture_blocker'] = dict(topic='/fixture/path_obstacles', data_type='PointCloud2',
                                            marking=True, clearing=False, obstacle_max_range=2.,
                                            min_obstacle_height=.02, max_obstacle_height=.5)
            nav_file = directory / 'nav2-fixture.yaml'
            nav_file.write_text(yaml.safe_dump(nav))
            navigation_parameters.append('config_file:=' + str(nav_file))
            obstacles = node.create_publisher(PointCloud2, '/fixture/path_obstacles', 4)
            clear = node.create_client(ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')
            path_flag = directory / 'fixture-path-block'
            clear_ack = directory / 'fixture-path-clear'
            block_cells = [(i * .05, j * .05, .25) for i in range(-4, 13) for j in range(-10, 11)]
            marked = False
            clearing = None
            clear_after = 0.

            def publish_route_obstacles():
                nonlocal marked, clearing, clear_after
                header = Header(stamp=node.get_clock().now().to_msg(), frame_id='base_link')
                if path_flag.exists():
                    clear_ack.unlink(missing_ok=True)
                    marked = True
                    clear_after = time.monotonic() + .30
                    obstacles.publish(create_cloud_xyz32(header, block_cells))
                    return
                # Replace the marking source's latest observation before clearing its old cells.
                obstacles.publish(create_cloud_xyz32(header, [(0., 0., 1.)]))
                if marked and clearing is None and time.monotonic() >= clear_after and clear.service_is_ready():
                    clearing = clear.call_async(ClearEntireCostmap.Request())
                elif clearing is not None and clearing.done():
                    if clearing.exception() is None:
                        marked = False
                        clear_ack.touch(mode=0o600)
                    clearing = None
                elif not marked and clearing is None:
                    clear_ack.touch(mode=0o600, exist_ok=True)

            node.create_timer(.10, publish_route_obstacles)
        if args.stable_localization:
            from p1_11_stable_localization import StableLocalization
            stable = StableLocalization(node, base, args.vehicle)
        else:
            launch('track_launch', 'date_adapter.launch.py')
            launch('track_launch', 'mola.launch.py')
            grid = yaml.safe_load(Path('model/launch/track_launch/robot_core/config/function/mola_grid.yaml').read_text())
            grid['aether_mola_grid']['ros__parameters']['map_root'] = str(map_root)
            if args.dynamic_grid:
                grid['aether_mola_grid']['ros__parameters']['scan_topic'] = '/fixture/grid_scan'
            grid_file = directory / 'grid.yaml'
            grid_file.write_text(yaml.safe_dump(grid))
            launch('track_launch', 'mola_grid.launch.py', 'params_file:=' + str(grid_file))
        launch('track_launch', 'navigation.launch.py', *navigation_parameters)
        launch('aether_velocity_arbiter', 'velocity_arbiter.launch.py')
        launch('aether_task_executor', 'task_executor.launch.py', config('aether_task_executor',
               vehicle_id=args.vehicle, state_file=str(directory / 'task.cbor'),
               enable_map_management=True, enable_localization_mode_control=not args.stable_localization,
               enable_follow_path=True, enable_fleet_follow=bool(fleet), enable_teleop=True, map_root=str(map_root)))
        client = gateway(True)
        if stopping:
            return
        if not args.serve_s:
            exercise(base, node, client, identity, args.vehicle, map_root, args.dynamic_grid)
            return
        if args.p1_11:
            if args.stable_localization:
                base.wait(lambda: stable.navigation_ready, 45, 'Synthetic localization / real Nav2 readiness')
                print('P111_STABLE_LOCALIZATION synthetic_pose_grid_cloud real_coordinator_nav2_serial', flush=True)
            else:
                initialize_map(client, identity, base, args.vehicle,
                               create_map=not (map_root / 'sim_airy' / 'v1').is_dir())
            print(f'P111_READY vehicle={args.vehicle} port={args.port}', flush=True)
        deadline = time.monotonic() + args.serve_s
        while not stopping and time.monotonic() < deadline:
            if any(child.poll() is not None for child in children):
                raise RuntimeError('A child exited during the isolated test window')
            base.spin()


if __name__ == '__main__':
    main()
