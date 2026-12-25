"""Measure short-stop boundaries using Jetson-local monotonic time."""

import itertools
import time
import uuid

from live_gateway import eventually, fixture_session


def exercise_timing(client, root, args, fixture):
    token = fixture_session(root / 'identity', client, 'p1-7-local-timing', 'operator', True)['access_token']

    def state():
        return client.request('GET', '/state', 200, token=token)

    def body(revision, **fields):
        return dict(vehicle_id=args.vehicle, expected_revision=revision,
                    request_id=str(uuid.uuid4()), **fields)

    def send(path, expected, request):
        return client.request('POST', path, expected, request, token)

    def observe(predicate):
        return eventually(lambda: snapshot if predicate(snapshot := fixture.operate(
            {'command': 'snapshot'})) else None)

    def ready():
        current = state()
        return current['safety']['drive_mode'] == 'AUTO' and current['localization']['ready'] and (
            current['localization']['binding'] is not None)

    eventually(ready)
    acquired = send('/control/leases', 201, body(state()['control']['revision']))
    lease = {key: acquired[key] for key in ('lease_id', 'lease_epoch')}
    renewals = itertools.count(1)
    renewal = '/control/leases/' + lease['lease_id'] + '/renew'

    def keep_until(at_ms):
        while fixture.elapsed_ms() < at_ms:
            send(renewal, 200, body(state()['control']['revision'], renew_seq=str(next(renewals)), **lease))
            time.sleep(min(1., max(0., (at_ms - fixture.elapsed_ms()) / 1000.)))

    def active_task():
        return client.request('GET', path, 200, token=token)['task']

    def operation(command, status=202):
        return send(path + '/' + command, status, body(active_task()['revision'], **lease))

    def start(points):
        send(renewal, 200, body(state()['control']['revision'], renew_seq=str(next(renewals)), **lease))
        current = state()
        goals = [{'x_m': x, 'y_m': 0., 'yaw_rad': 0.} for x in points]
        target = {'type': 'navigate_to_pose', 'goal': goals[0]} if len(goals) == 1 else {
            'type': 'navigate_through_poses', 'goals': goals}
        request = body(current['control']['revision'], binding=current['localization']['binding'],
                       **lease, **target)

        def submit():
            reply = send('/tasks', (202, 503), request)
            if 'task' in reply:
                return reply['task']
            assert reply['error']['code'] == 'NOT_READY'
            return None

        return '/tasks/' + eventually(submit, timeout=2.)['task_id']

    def current_goal():
        return observe(lambda s: s['arbiter']['state'] == 3 and
                       any(goal['active'] for goal in s['goals']))['goals'][-1]['uuid']

    def stage(reason, task_id):
        snapshot = observe(lambda s: any(e.get('reason') == reason and
                           e.get('task_id') == task_id for e in s['events']))
        return next(e['t_ms'] for e in reversed(snapshot['events'])
                    if e.get('reason') == reason and e.get('task_id') == task_id)

    def short_stop():
        send(renewal, 200, body(state()['control']['revision'], renew_seq=str(next(renewals)), **lease))
        # The ROS action can appear before the gateway has its RUNNING view.
        eventually(lambda: (task := state().get('active_task')) and
                   task['task_id'] == path.split('/')[-1] and task['status'] == 'RUNNING')
        send('/safety/estop/soft', 200, body(state()['safety']['revision'], active=True, **lease))
        started = stage('ESTOP_SHORT_STOP', path.split('/')[-1])
        observe(lambda s: s['arbiter']['state'] == 0 and s['nx_velocity']['linear_x'] == 0)
        eventually(lambda: state()['safety']['soft_continue_available'])
        return started

    def reset_body():
        task = active_task()
        return body(state()['safety']['revision'], clear_app_soft=True, **lease,
                    continue_task=dict(task_id=task['task_id'], execution_epoch=task['execution_epoch'],
                                       task_revision=task['revision']))

    def reset():
        send(renewal, 200, body(state()['control']['revision'], renew_seq=str(next(renewals)), **lease))
        assert send('/safety/estop/reset', 200, reset_body())['reset_outcome'] == 'RESET_ONLY'

    def cancel():
        send(renewal, 200, body(state()['control']['revision'], renew_seq=str(next(renewals)), **lease))
        operation('cancel')
        eventually(lambda: active_task()['status'] == 'CANCELED')

    path = start([.5])
    first_uuid = current_goal()
    started = short_stop()
    request = reset_body()
    keep_until(started + 2600)
    attempted = fixture.elapsed_ms() - started
    reply = send('/safety/estop/reset', 200, request)
    assert attempted < 3000 and reply['reset_outcome'] == 'CONTINUED', (attempted, reply['reset_outcome'])
    observed = stage('ESTOP_CONTINUED', path.split('/')[-1]) - started
    same = observe(lambda s: s['arbiter']['state'] == 3)
    assert same['goal_count'] == 1 and same['goals'][-1]['uuid'] == first_uuid
    assert send('/safety/estop/reset', 200, request) == reply
    assert fixture.operate({'command': 'snapshot'})['arbiter']['lease_epoch'] == same['arbiter']['lease_epoch']
    print(f'PASS inside: request={attempted:.1f} ms, continued={observed:.1f} ms, UUID={first_uuid}, '
          f'epoch={active_task()["execution_epoch"]}, replay same receipt and one grant', flush=True)
    cancel()

    path = start([.5, 1., 1.5])
    old = current_goal()
    fixture.operate({'command': 'goal', 'uuid': old, 'remaining': 2})
    eventually(lambda: (active_task().get('feedback') or {}).get('remaining_poses') == 2)
    started = short_stop()
    keep_until(started + 2700)
    assert state()['safety']['soft_continue_available']
    keep_until(started + 3250)
    assert not state()['safety']['soft_continue_available']
    attempted = fixture.elapsed_ms() - started
    rejection = operation('continue', 404)
    waiting = stage('ESTOP_WAIT_EXPLICIT_RESUME', path.split('/')[-1]) - started
    assert rejection['error']['code'] == 'NOT_FOUND'
    reset()
    eventually(lambda: active_task()['resume_allowed'])
    resumed = operation('resume')['task']
    new = current_goal()
    assert old != new
    assert fixture.operate({'command': 'snapshot'})['goals'][-1]['points'] == [[1., 0.], [1.5, 0.]]
    print(f'PASS outside: explicit-wait={waiting:.1f} ms, request={attempted:.1f} ms, '
          f'old={old}, new={new}, epoch={resumed["execution_epoch"]}, suffix=[1.0, 1.5]', flush=True)
    cancel()

    path = start([.5])
    old = current_goal()
    started = short_stop()
    fixture.operate({'command': 'goal', 'uuid': old, 'abort': True})
    ended = stage('ESTOP_WAIT_EXPLICIT_RESUME', path.split('/')[-1]) - started
    eventually(lambda: not state()['safety']['soft_continue_available'])
    eventually(lambda: state()['safety']['chassis_estop_active'] is False)
    attempted = fixture.elapsed_ms() - started
    assert operation('continue', 404)['error']['code'] == 'NOT_FOUND'
    assert ended < 3000 and attempted < 3000
    reset()
    eventually(lambda: active_task()['resume_allowed'])
    operation('resume')
    assert current_goal() != old
    print(f'PASS old Goal terminal: explicit-wait={ended:.1f} ms, rejected continue={attempted:.1f} ms, '
          f'old={old}, terminal=injected_abort', flush=True)
    cancel()

    path = start([.5])
    current_goal()
    started = short_stop()
    before = fixture.operate({'command': 'snapshot'})
    fixture.set_inputs({'state': 'off'})
    observe(lambda s: not s['drive']['state_fresh'])
    eventually(lambda: not state()['safety']['drive_feedback_fresh'])
    attempted = fixture.elapsed_ms() - started
    assert send('/safety/estop/reset', 409, reset_body())['error']['code'] == 'DRIVE_FEEDBACK_STALE'
    outage = fixture.operate({'command': 'snapshot'})
    assert outage['arbiter']['lease_epoch'] == before['arbiter']['lease_epoch']
    assert outage['serial']['nonzero'] == before['serial']['nonzero']
    fixture.set_inputs({'state': 'on'})
    observe(lambda s: s['drive']['state_fresh'])
    keep_until(started + 3250)
    after = fixture.operate({'command': 'snapshot'})
    assert after['arbiter']['lease_epoch'] == before['arbiter']['lease_epoch']
    assert after['serial']['nonzero'] == before['serial']['nonzero']
    assert after['goal_count'] == before['goal_count'] and after['arbiter']['source'] == 0
    print(f'PASS STATE outage: rejected continue={attempted:.1f} ms, unchanged revoke epoch='
          f'{after["arbiter"]["lease_epoch"]} and nonzero count={after["serial"]["nonzero"]}', flush=True)
    cancel()
    send('/control/leases/' + lease['lease_id'] + '/release', 200,
         body(state()['control']['revision'], **lease))
