"""F22. Run only inside the isolated Jazzy test container, no devices or vehicle."""
import os
import subprocess
import sys
import tempfile
import time
import uuid
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from nav2_msgs.action import FollowPath
from rclpy.action import ActionServer
from rclpy.qos import QoSProfile, DurabilityPolicy
from tf2_ros import TransformBroadcaster
from zkxs_task_executor.msg import ControlLease, GoalPose, MapBinding, Readiness, TaskStatus, TaskView
from zkxs_task_executor.srv import GetTask, MutateTask, ProgramAction
from zkxs_task_executor.msg import ProgramState
from zkxs_velocity_arbiter.msg import ArbiterStatus, DriveSafety, SpeedAuthorization


# Controlled peers run only as children of the test Task's real program supervisor.
ACTIONS = ("navigate_to_pose", "navigate_through_poses", "follow_path", "compute_path_to_pose",
           "compute_path_through_poses", "backup", "wait")
STATUS_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def peer(name):
    from lifecycle_msgs.srv import GetState
    from mola_msgs.srv import MolaRuntimeParamGet, MolaRuntimeParamSet
    from nav2_msgs.srv import ManageLifecycleNodes
    from std_srvs.srv import Trigger

    n = rclpy.create_node("fake_" + name.split(".")[0])

    def service(kind, path):
        def reply(_, response):
            if kind is Trigger:
                response.success = True
            return response
        n.create_service(kind, path, reply)

    if name == "mola.launch.py":
        service(MolaRuntimeParamGet, "/mola_runtime_param_get")
        service(MolaRuntimeParamSet, "/mola_runtime_param_set")
    elif name == "mola_grid.launch.py":
        for op in ("new_map", "pause_map"):
            service(Trigger, "/zkxs_mola_grid/" + op)
    elif name == "navigation.launch.py":
        for server in ("controller_server", "planner_server", "behavior_server", "bt_navigator"):
            service(GetState, "/" + server + "/get_state")
        service(ManageLifecycleNodes, "/lifecycle_manager_navigation/manage_nodes")
        service(Trigger, "/lifecycle_manager_navigation/is_active")

        def abort(handle):
            handle.abort()
            return FollowPath.Result(error_code=FollowPath.Result.NO_VALID_CONTROL)

        action = ActionServer(n, FollowPath, "/follow_path", abort)
        for key in ACTIONS:
            if key != "follow_path":
                n.create_publisher(GoalStatusArray, f"/{key}/_action/status", STATUS_QOS)
    else:
        raise AssertionError(name)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    return 0


def run(root):
    node = rclpy.create_node("restart_probe")
    vehicle = "zkxs-f22-isolated"
    state = root / "tasks.cbor"
    exe = Path(get_package_prefix("zkxs_task_executor")) / "lib/zkxs_task_executor/task_executor_node"
    task_proc = None
    views, grants, goals = [], [], []
    drive = node.create_publisher(DriveSafety, "/control/drive_safety", 10)
    ack = node.create_publisher(ArbiterStatus, "/control/arbiter_status", 10)
    lease = node.create_publisher(ControlLease, "/task_executor/control_lease", 10)
    pose_tf = TransformBroadcaster(node)
    ready = node.create_publisher(Readiness, "/task_executor/readiness", 10)
    node.create_subscription(SpeedAuthorization, "/control/speed_authorization", grants.append, 10)
    node.create_subscription(TaskView, "/task_executor/view", views.append, 64)
    get = node.create_client(GetTask, "/zkxs_task_executor/get")
    mutate = node.create_client(MutateTask, "/zkxs_task_executor/mutate")
    binding = MapBinding(kind=1, map_id="map", version="v1", coordinate_epoch=1)
    control = dict(principal="probe", lease_id="probe", lease_epoch=1)
    pubs = {}
    parked = paused = no_ack = moving = stale = emergency = False
    old_time = None
    blocked = "backup"
    localization = True
    observed_epoch = 31
    programs = []
    program = node.create_client(ProgramAction, "/zkxs_task_executor/program_action")
    node.create_subscription(ProgramState, "/zkxs_task_executor/program_state", programs.append, 10)

    def execute(handle):
        goals.append(handle)
        if len(goals) < 3:
            handle.abort()
            return FollowPath.Result(error_code=FollowPath.Result.NO_VALID_CONTROL)
        handle.succeed()
        return FollowPath.Result()

    def launch(managed=False):
        nonlocal task_proc
        if task_proc:
            task_proc.terminate()
            task_proc.wait(timeout=6)
        views.clear()
        programs.clear()
        args = [exe, "--ros-args", "-p", f"vehicle_id:={vehicle}",
                "-p", f"state_file:={state}", "-p", "enable_follow_path:=true"]
        env = os.environ.copy()
        if managed:
            env["PATH"] = str(root) + ":" + env["PATH"]
            wrapper = root / "ros2"
            wrapper.write_text(f'#!/bin/sh\nexec {sys.executable} "{Path(__file__).resolve()}" --peer "$2"\n')
            wrapper.chmod(0o700)
            args.extend(["-p", "enable_business_process_control:=true", "-p",
                         "program_vehicle_package:=zkxs_task_executor"])
        task_proc = subprocess.Popen(args, env=env)

    def pump():
        nonlocal observed_epoch
        assert task_proc.poll() is None
        t = node.get_clock().now().to_msg()
        if not paused:
            drive.publish(DriveSafety(stamp=old_time or t, healthy=True, board_feedback=True,
                                      board_online=True, state_fresh=True, mode_valid=True,
                                      automatic_mode=not parked, parking_mode=parked,
                                      standstill=not moving, standstill_valid=True,
                                      emergency_stop=emergency))
        if not no_ack:
            if grants:
                observed_epoch = max(observed_epoch, grants[-1].lease_epoch)
            ack.publish(ArbiterStatus(stamp=t, lease_epoch=observed_epoch, health_fresh=True,
                                      drive_healthy=not parked, standstill_confirmed=True,
                                      estop_latched=emergency))
        if localization:
            # Fixed routes verify a recent map pose at the first waypoint before dispatch.
            pose = TransformStamped()
            pose.header.stamp = t
            pose.header.frame_id = "map"
            pose.child_frame_id = "base_link"
            pose.transform.rotation.w = 1.0
            pose_tf.sendTransform(pose)
            ready.publish(Readiness(stamp=t, binding=binding, localization_ready=True, tf_ready=True,
                                    navigation_ready=True, costmap_ready=True))
        lease.publish(ControlLease(stamp=t, revision=1, active=True, **control))
        for key, pub in pubs.items():
            if key == "wait" and stale:
                continue
            status = GoalStatus.STATUS_CANCELING if key == blocked else GoalStatus.STATUS_SUCCEEDED
            pub.publish(GoalStatusArray(status_list=[GoalStatus(status=status)]))
        until = time.monotonic() + .03
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.005)

    def wait(predicate, seconds=5):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            pump()
            if predicate():
                return
        raise AssertionError((views[-1:] or "no view", grants[-1:]))

    def hold(seconds=.45):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            pump()

    def call(client, request):
        wait(client.service_is_ready)
        future = client.call_async(request)
        wait(future.done)
        return future.result()

    def read():
        return call(get, GetTask.Request(vehicle_id=vehicle))

    def check(reason):
        hold()
        result = read()
        assert result.task.reason == "RECOVERY_REQUIRED" and not result.resume_allowed, result
        assert result.resume_block_reason == reason, result
        assert views[-1].resume_block_reason == reason
        print("protected", reason)

    def write(command, revision=1, **kw):
        return MutateTask.Request(vehicle_id=vehicle, operation=command, request_id=str(uuid.uuid4()),
                                  expected_revision=revision, **control, **kw)

    server = ActionServer(node, FollowPath, "/follow_path", execute)
    try:
        launch()
        hold(1.6)
        req = write(5, binding=binding, path=[GoalPose(), GoalPose(x_m=1.)])
        accepted = call(mutate, req)
        assert accepted.accepted, accepted
        wait(lambda: views and views[-1].resume_allowed)
        first = read().task
        assert first.status == TaskStatus.BLOCKED
        resume = write(3, first.revision, task_id=first.task_id)
        assert call(mutate, resume).accepted
        wait(lambda: len(goals) == 2 and views[-1].resume_allowed)
        assert read().task.execution_epoch == 2
        print("PASS same-process BLOCKED resume")
        server.destroy()
        server = None
        localization = False
        parked = paused = no_ack = True
        launch()
        wait(lambda: views and views[-1].task.reason == "RECOVERY_REQUIRED")
        baseline = state.read_bytes()
        mark = len(grants)
        check("WAITING_FOR_ARBITER_LOCK")
        old_time = node.get_clock().now().to_msg()
        no_ack = False
        check("WAITING_FOR_DRIVE_FEEDBACK")
        paused = False
        check("WAITING_FOR_DRIVE_FEEDBACK")
        old_time = None
        moving = True
        check("WAITING_FOR_STANDSTILL")
        moving = False
        emergency = True
        check("ESTOP_ACTIVE")
        emergency = False
        check("WAITING_FOR_GOAL_TERMINATION")
        assert call(mutate, req) == accepted
        assert call(mutate, write(3, read().task.revision, task_id=first.task_id)).error_code == "RECOVERY_REQUIRED"
        for name in ACTIONS:
            pubs[name] = node.create_publisher(GoalStatusArray, f"/{name}/_action/status", STATUS_QOS)
        check("WAITING_FOR_GOAL_TERMINATION")
        stale = True
        hold()
        blocked = None
        check("WAITING_FOR_GOAL_TERMINATION")
        observed_epoch += 40
        hold()
        assert grants[-1].lease_epoch > 70
        stale = False
        wait(lambda: views[-1].task.status == TaskStatus.FAILED)
        terminal = read().task
        assert terminal.reason == "INTERRUPTED_BY_RESTART" and terminal.execution_epoch == 2
        assert all(a.source == 0 for a in grants[mark:]) and len(goals) == 2
        launch()
        hold(1.)
        assert read().task == terminal and call(mutate, req) == accepted
        for pub in pubs.values():
            node.destroy_publisher(pub)
        pubs.clear()
        localization = True
        parked = False
        server = ActionServer(node, FollowPath, "/follow_path", execute)
        hold(.7)
        assert call(mutate, write(5, binding=binding, path=req.path)).accepted
        wait(lambda: views[-1].task.status == TaskStatus.SUCCEEDED)
        assert len(goals) == 3
        server.destroy()
        server = None
        parked = True
        localization = False
        print("PASS PARK, no localization, old action, expiry, epoch, restart, receipt, no rerun")
        task_proc.terminate()
        task_proc.wait(timeout=6)
        task_proc = None
        state.write_bytes(baseline)
        paused = True
        launch()
        wait(lambda: views and views[-1].task.reason == "RECOVERY_REQUIRED")
        state.rename(root / "intact")
        state.mkdir()  # atomic rename cannot replace a directory, including as root
        for name in ACTIONS:
            pubs[name] = node.create_publisher(GoalStatusArray, f"/{name}/_action/status", STATUS_QOS)
        paused = False
        wait(lambda: views[-1].resume_block_reason == "STORAGE_FAILED")
        check("STORAGE_FAILED")
        assert (root / "intact").read_bytes() == baseline
        print("PASS storage fault keeps protection")
        task_proc.terminate()
        task_proc.wait(timeout=6)
        task_proc = None
        state.rmdir()
        state.write_bytes(baseline)
        for pub in pubs.values():
            node.destroy_publisher(pub)
        pubs.clear()
        launch(managed=True)
        wait(lambda: programs and views)
        check("WAITING_FOR_PROGRAM_START")
        start = ProgramAction.Request(vehicle_id=vehicle, request_id=str(uuid.uuid4()),
                                      action="start", expected_revision=programs[-1].revision, **control)
        result = call(program, start)
        assert result.accepted, result
        wait(lambda: programs[-1].status in ("SUCCEEDED", "FAILED"), 16)
        assert programs[-1].status == "SUCCEEDED", programs[-1]
        wait(lambda: views[-1].task.status == TaskStatus.FAILED)
        print("PASS managed start after legacy journal without localization")
        parked = False
        localization = True
        hold(.5)
        new = call(mutate, write(5, binding=binding, path=req.path))
        assert new.accepted, new
        wait(lambda: views[-1].resume_allowed)
        task_proc.terminate()
        task_proc.wait(timeout=12)
        task_proc = None
        managed_record = state.read_bytes()
        localization = False
        parked = True
        active = node.create_publisher(GoalStatusArray, "/backup/_action/status", STATUS_QOS)
        active.publish(GoalStatusArray(status_list=[GoalStatus(status=GoalStatus.STATUS_EXECUTING)]))
        launch(managed=True)
        wait(lambda: views and views[-1].task.reason == "RECOVERY_REQUIRED")
        check("WAITING_FOR_GOAL_TERMINATION")
        active.publish(GoalStatusArray())
        check("WAITING_FOR_GOAL_TERMINATION")
        other = GoalStatus(status=GoalStatus.STATUS_ABORTED)
        other.goal_info.goal_id.uuid[0] = 7
        active.publish(GoalStatusArray(status_list=[other]))
        check("WAITING_FOR_GOAL_TERMINATION")
        active.publish(GoalStatusArray(status_list=[GoalStatus(status=GoalStatus.STATUS_ABORTED)]))
        wait(lambda: views[-1].task.status == TaskStatus.FAILED)
        assert read().task.reason == "INTERRUPTED_BY_RESTART"
        print("PASS recorded process group exit, retained active recovery veto and terminal report")

        task_proc.terminate()
        task_proc.wait(timeout=6)
        task_proc = None
        node.destroy_publisher(active)
        # Point only the disposable CBOR copy at a real, separately supervised
        # Linux group. Simulate loss of its publisher before the group exits.
        with subprocess.Popen(["sleep", "30"], start_new_session=True) as child:
            try:
                key = b"navigation_group"
                assert managed_record.count(key) == 1
                pos = managed_record.index(key) + len(key)
                tag = managed_record[pos]
                size = 1 if tag < 24 else {24: 2, 25: 3, 26: 5}[tag]
                state.write_bytes(managed_record[:pos] + bytes([26]) + child.pid.to_bytes(4, "big")
                                  + managed_record[pos + size:])
                active = node.create_publisher(GoalStatusArray, "/backup/_action/status", STATUS_QOS)
                active.publish(GoalStatusArray(status_list=[GoalStatus(status=GoalStatus.STATUS_EXECUTING)]))
                launch(managed=True)
                wait(lambda: views and views[-1].task.reason == "RECOVERY_REQUIRED")
                check("WAITING_FOR_GOAL_TERMINATION")
                node.destroy_publisher(active)
                check("WAITING_FOR_GOAL_TERMINATION")
            finally:
                child.terminate()
        wait(lambda: views[-1].task.status == TaskStatus.FAILED)
        assert read().task.reason == "INTERRUPTED_BY_RESTART"
        print("PASS lost publisher stays protected until kernel confirms old group exited")
    finally:
        if task_proc and task_proc.poll() is None:
            task_proc.terminate()
            task_proc.wait(timeout=6)
        if server:
            server.destroy()
        node.destroy_node()


if __name__ == "__main__":
    if os.getenv("ROS_DOMAIN_ID") != "197" or os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST":
        raise SystemExit("requires isolated ROS domain 197, LOCALHOST")
    if len(sys.argv) == 3 and sys.argv[1] == "--peer":
        rclpy.init(args=[])
        sys.exit(peer(Path(sys.argv[2]).name))
    rclpy.init()
    with tempfile.TemporaryDirectory() as tmp:
        run(Path(tmp))
    rclpy.shutdown()
