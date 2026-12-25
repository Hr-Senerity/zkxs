"""P1 real TLS gateway and real Box node with an isolated RGB service fixture."""

import itertools
import json
import struct
import threading
import time
import uuid

import rclpy
import yaml
from mola_msgs.srv import MolaRuntimeParamGet, MolaRuntimeParamSet
from aether_camera_interfaces.srv import GetRgbState, ApplyRgb
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2, PointField
from aether_task_executor.msg import ProgramState

from live_gateway import eventually, stop


MOLA_MODULE = 'mola::LidarOdometry:lidar_odom'


def exercise(client, identity, args, node, fixture_session, task_executor, executor):
    operator = fixture_session(identity, client, 'parameter-operator', 'operator')['access_token']
    observer = fixture_session(identity, client, 'parameter-observer', 'observer')['access_token']

    def group(name):
        return client.request('GET', '/parameters?group=' + name, 200, token=observer)

    def navigation_activity():
        return client.request('GET', '/state', 200, token=observer)['navigation_goal_activity']

    def acquire():
        current = client.request('GET', '/state', 200, token=operator)['control']
        return client.request('POST', '/control/leases', 201, dict(
            vehicle_id=args.vehicle, request_id=str(uuid.uuid4()), expected_revision=current['revision']), operator)

    eventually(lambda: navigation_activity() == 'IDLE')

    values = eventually(lambda: view if (view := group('box'))['available'] else None)
    lease = acquire()
    lease_fields = dict(lease_id=lease['lease_id'], lease_epoch=lease['lease_epoch'])

    renewals = itertools.count(1)
    def renew():
        current = client.request('GET', '/state', 200, token=operator)['control']
        client.request('POST', '/control/leases/' + lease['lease_id'] + '/renew', 200,
                       dict(vehicle_id=args.vehicle, request_id=str(uuid.uuid4()),
                            expected_revision=current['revision'], renew_seq=str(next(renewals)),
                            **lease_fields), operator)

    request = dict(vehicle_id=args.vehicle, group='box', lease_id=lease['lease_id'],
                   lease_epoch=lease['lease_epoch'], expected_group_revision=values['group_revision'])
    box = dict(enabled=True, mode='keep_inside', min_x_m=-1., max_x_m=1.,
               min_y_m=-1., max_y_m=1., min_z_m=-1., max_z_m=1.)
    invalid = request | dict(request_id=str(uuid.uuid4()), values=box | {'min_x_m': 2.})
    assert client.request('POST', '/parameters', 422, invalid, operator)['error']['code'] == 'INVALID_ARGUMENT'
    assert group('box')['effective_values'] == values['effective_values']

    operation = request | dict(request_id=str(uuid.uuid4()), values=box)
    client.request('POST', '/parameters', 403, operation, observer)
    renew()
    accepted = client.request('POST', '/parameters', 202, operation, operator)
    assert accepted['status'] == 'ACCEPTED'
    route = '/parameters?request_id=' + operation['request_id']
    client.request('GET', route, 404, token=observer)

    def receipt():
        result = client.request('GET', route, 200, token=operator)
        return result if result['status'] != 'ACCEPTED' else None

    applied = eventually(receipt)
    assert applied['status'] == 'APPLIED' and applied['effective_values'] == box, applied
    assert client.request('POST', '/parameters', 200, operation, operator) == applied
    assert group('box')['group_revision'] == applied['group_revision']
    changed = operation | {'values': box | {'enabled': False}}
    assert client.request('POST', '/parameters', 409, changed, operator)['error']['code'] == 'ID_CONFLICT'
    stale = changed | {'request_id': str(uuid.uuid4())}
    assert client.request('POST', '/parameters', 409, stale, operator)['error']['code'] == 'STALE_REVISION'
    renew()

    output = []
    node.create_subscription(PointCloud2, '/lidar/points_filtered', output.append, qos_profile_sensor_data)
    publisher = node.create_publisher(PointCloud2, '/lidar/points_raw', qos_profile_sensor_data)
    cloud = PointCloud2(height=1, width=4, is_dense=True, point_step=12, row_step=48)
    cloud.fields = [PointField(name=axis, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                    for i, axis in enumerate('xyz')]
    cloud.data = struct.pack('<12f', 0, 0, 0, 1, 0, 0, -1, 0, 0, 1.01, 0, 0)

    def filtered():
        publisher.publish(cloud)
        return output[-1] if output else None

    message = eventually(filtered)
    assert message.width == 3 and struct.unpack('<9f', message.data) == (0, 0, 0, 1, 0, 0, -1, 0, 0)
    print('PASS Box atomic validation, operator/lease, UUID query, idempotency, stale revision and actual output')
    stop(task_executor)
    eventually(lambda: navigation_activity() == 'UNKNOWN')
    print('PASS real executor IDLE and expired executor sample UNKNOWN through V1')

    nav_group = 'nav2_goal_progress'
    assert not group(nav_group)['available']
    program = node.create_publisher(ProgramState, '/aether_task_executor/program_state',
                                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def publish_stopped():
        program.publish(ProgramState(stamp=node.get_clock().now().to_msg(),
                                     vehicle_id=args.vehicle, revision=1, state='STOPPED'))

    heartbeat = node.create_timer(.1, publish_stopped)

    def change(name, snapshot, edits):
        return request | dict(group=name, request_id=str(uuid.uuid4()),
                              expected_group_revision=snapshot['group_revision'], values=edits)

    def absent(name, edits):
        view = group(name)
        assert not view['available'] and view['effective_values'] is None
        renew()
        reply = client.request('POST', '/parameters', 503, change(name, view, edits), operator)
        assert reply['error']['code'] == 'NOT_READY'

    eventually(lambda: client.request('GET', '/state', 200, token=operator)['program']['state'] == 'STOPPED')
    absent(nav_group, {'xy_goal_tolerance': .19})
    absent('nav2_critics', {'path_align': 4.})
    absent('mola_gicp', dict(max_icp_iterations=10, decimated_points_map=8000, decimated_points_icp=2000))
    node.destroy_timer(heartbeat)
    node.destroy_publisher(program)
    print('PASS no staging for missing Nav2 or MOLA services even with a STOPPED program')

    goals = dict(xy_goal_tolerance=.15, yaw_goal_tolerance=.2, required_movement_radius=.2,
                 required_movement_angle=.3, movement_time_allowance=6.)
    scales = dict(path_align=6., goal_align=8., path_dist=6., goal_dist=3.,
                  base_obstacle=.02, obstacle_footprint=.02)
    writes = []

    def start_controller():
        controller = rclpy.create_node('controller_server')
        for key, value in goals.items():
            plugin = 'goal_checker' if key in ('xy_goal_tolerance', 'yaw_goal_tolerance') else 'progress_checker'
            controller.declare_parameter(f'{plugin}.{key}', value)
        for key, value in scales.items():
            critic = ''.join(word.title() for word in key.split('_'))
            controller.declare_parameter(f'FollowPath.{critic}.scale', value)
        controller.declare_parameter('goal_checker.plugin', 'aether_dwb_hot::HotGoalChecker')
        controller.declare_parameter('progress_checker.plugin', 'aether_dwb_hot::HotProgressChecker')
        controller.declare_parameter('FollowPath.plugin', 'aether_dwb_hot::HotDwbLocalPlanner')
        controller.add_post_set_parameters_callback(lambda params: writes.append([p.name for p in params]))
        executor.add_node(controller)
        return controller

    def online(name, expected):
        return eventually(lambda: v if (v := group(name))['available'] and
                          v['effective_values'] == expected else None)

    controller = start_controller()
    try:
        for name, base, key, value, ros_key in (
            (nav_group, goals, 'xy_goal_tolerance', .23, 'goal_checker.xy_goal_tolerance'),
            ('nav2_critics', scales, 'path_align', 4., 'FollowPath.PathAlign.scale'),
        ):
            snapshot = online(name, base)
            assert not {'default_values', 'startup_values', 'pending_values', 'configuration_source'} & snapshot.keys()
            renew()
            for invalid in ({}, {key: None}, {key: True}, {'unknown': 1}, {key: base[key]},
                            {key: value, 'base_obstacle': 0.}):
                client.request('POST', '/parameters', 422, change(name, snapshot, invalid), operator)
            assert not writes
            edit = change(name, snapshot, {key: value})
            client.request('POST', '/parameters', 202, edit, operator)
            route = '/parameters?request_id=' + edit['request_id']
            result = eventually(receipt)
            assert result['status'] == 'APPLIED' and result['effective_values'] == base | {key: value}
            assert client.request('POST', '/parameters', 200, edit, operator) == result
            assert writes == [[ros_key]]
            writes.clear()
            assert online(name, result['effective_values'])['group_revision'] != snapshot['group_revision']
    finally:
        executor.remove_node(controller)
        controller.destroy_node()
    eventually(lambda: not group('nav2_critics')['available'])
    absent('nav2_critics', {'path_align': 5.})
    controller = start_controller()
    try:
        online(nav_group, goals)
        online('nav2_critics', scales)
        assert receipt() == result and not writes
    finally:
        executor.remove_node(controller)
        controller.destroy_node()
    print('PASS Nav2 live subsets, null/empty/collision rejection, node restart and historical receipt')

    initial_budget = dict(max_icp_iterations=16, decimated_points_map=10000, decimated_points_icp=3000)
    observed_budget = ('startup', initial_budget)
    queued_budget = []

    def mola_state(_request, response):
        token, budget = observed_budget
        response.parameters = json.dumps({MOLA_MODULE: dict(
            p1_applied_token=token, p1_effective_iterations=budget['max_icp_iterations'],
            p1_effective_map_points=budget['decimated_points_map'],
            p1_effective_icp_points=budget['decimated_points_icp'])})
        return response

    def mola_write(request, response):
        queued_budget.append(yaml.safe_load(request.parameters)[MOLA_MODULE])
        response.success = True
        return response

    node.create_service(MolaRuntimeParamGet, '/mola_runtime_param_get', mola_state)
    node.create_service(MolaRuntimeParamSet, '/mola_runtime_param_set', mola_write)
    mola = eventually(lambda: view if (view := group('mola_gicp'))['effective_values'] == initial_budget else None)
    edited_budget = initial_budget | {'max_icp_iterations': 12}
    edit = request | dict(group='mola_gicp', request_id=str(uuid.uuid4()),
                          expected_group_revision=mola['group_revision'], values=edited_budget)
    renew()
    client.request('POST', '/parameters', 202, edit, operator)
    mola_route = '/parameters?request_id=' + edit['request_id']

    def mola_receipt(status):
        view = client.request('GET', mola_route, 200, token=operator)
        return view if view['status'] == status else None

    eventually(lambda: mola_receipt('UNCERTAIN'))
    assert len(queued_budget) == 1
    observed_budget = ('unrelated-frame', edited_budget)
    eventually(lambda: group('mola_gicp')['effective_values'] == edited_budget)
    assert mola_receipt('UNCERTAIN')
    observed_budget = (queued_budget[0]['p1_token'], edited_budget)
    result = eventually(lambda: mola_receipt('APPLIED'))
    assert result['effective_values'] == edited_budget
    assert client.request('POST', '/parameters', 200, edit, operator) == result
    print('PASS a matching late MOLA token settles the same UUID; foreign token with identical values cannot')

    camera_values = dict(enabled=False, exposure=35, gain=8)
    camera_token = ''
    entered = threading.Event()
    exited = threading.Event()
    backend_reject = False

    def rgb_state(_request, response):
        response.success = True
        response.data = json.dumps(dict(values=camera_values, p1_applied_token=camera_token,
                                       stream_active=camera_values['enabled'], preview_only=True, auto_exposure=False,
                                       driver_dependencies=dict(depth_registration=False, colored_point_cloud=False,
                                                                d2c_viewer=False),
                                       exposure_bounds=[1, 100], gain_bounds=[1, 20]))
        return response

    writes = []

    def rgb_write(request, response):
        nonlocal camera_values, camera_token
        data = json.loads(request.data)
        token = data.pop('p1_token')
        writes.append(data)
        original = camera_values
        entered.set()
        time.sleep(2.0)
        camera_values = {key: original[key] if value is None else value for key, value in data.items()}
        if backend_reject:
            camera_values = original
            response.message = 'Isolated device write failed; previous values restored'
        else:
            camera_token = token
            response.success = True
        exited.set()
        return response

    node.create_service(GetRgbState, '/camera/p1_rgb_state', rgb_state)
    node.create_service(ApplyRgb, '/camera/p1_rgb_apply', rgb_write)

    def camera(preview_only):
        view = group('camera_rgb')
        facts = view['camera_rgb']
        return facts if facts and facts['preview_only'] is preview_only else None

    assert eventually(lambda: camera(True))['downstream_non_preview_subscriptions'] == 0
    unknown = node.create_subscription(Image, '/camera/color/image_raw', lambda _msg: None, qos_profile_sensor_data)
    facts = eventually(lambda: camera(False))
    assert facts['driver_preview_only'] is True and facts['downstream_non_preview_subscriptions'] == 1
    node.destroy_subscription(unknown)
    eventually(lambda: camera(True))
    assert not writes
    print('PASS RGB backend reports drive and downstream facts separately; unknown RGB subscriber clears preview-only')

    lease = acquire()
    lease_fields = dict(lease_id=lease['lease_id'], lease_epoch=lease['lease_epoch'])

    def change_rgb(values):
        renew()
        readback = group('camera_rgb')
        operation = dict(vehicle_id=args.vehicle, group='camera_rgb', values=values, **lease_fields,
                         request_id=str(uuid.uuid4()), expected_group_revision=readback['group_revision'])
        entered.clear()
        exited.clear()
        assert client.request('POST', '/parameters', 202, operation, operator)['status'] == 'ACCEPTED'
        assert entered.wait(3)
        renew()
        assert not exited.is_set(), 'lease renewal waited for RGB service completion'
        route = '/parameters?request_id=' + operation['request_id']

        def completion():
            result = client.request('GET', route, 200, token=operator)
            return result if result['status'] != 'ACCEPTED' else None

        return eventually(completion)

    switched = change_rgb(dict(enabled=True, exposure=None, gain=None))
    assert switched['status'] == 'APPLIED' and switched['effective_values'] == dict(enabled=True, exposure=35, gain=8)
    enabled = dict(enabled=True, exposure=42, gain=11)
    result = change_rgb(enabled)
    assert result['status'] == 'APPLIED' and result['effective_values'] == enabled, result
    assert camera(True)['stream_active'] is True
    backend_reject = True
    result = change_rgb(dict(enabled=False, exposure=None, gain=None))
    assert result['status'] == 'FAILED' and result['effective_values'] == enabled, result
    assert camera_values == enabled and len(writes) == 3
    print('PASS HTTPS RGB switch, exposure and gain readback, lease renewal during device work and failed device rollback')
