"""Task handoff tests. Only for an isolated, offline Jazzy test container."""
import os
from pathlib import Path
import subprocess
import tempfile
import time
import uuid

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from ament_index_python.packages import get_package_prefix
from nav2_msgs.action import FollowPath, NavigateThroughPoses, NavigateToPose
from rclpy.qos import QoSProfile, DurabilityPolicy
from aether_task_executor.msg import ControlLease, GoalPose, MapBinding, Readiness, TaskStatus
from aether_task_executor.srv import GetTask, MutateTask
from aether_velocity_arbiter.msg import ArbiterStatus, DriveSafety, SpeedAuthorization


def run(root):
    n = rclpy.create_node("terminal_probe")
    vehicle = "isolated-a11"
    stamp = lambda: n.get_clock().now().to_msg()
    lease = dict(principal="test", lease_id="one", lease_epoch=1)
    binding = MapBinding(kind=1, map_id="demo", version="v1", coordinate_epoch=1)
    drive = n.create_publisher(DriveSafety, "/control/drive_safety", 10)
    ack = n.create_publisher(ArbiterStatus, "/control/arbiter_status", 10)
    holder = n.create_publisher(ControlLease, "/task_executor/control_lease", 10)
    ready = n.create_publisher(Readiness, "/task_executor/readiness", 10)
    grants, requests, canceled = [], [], []
    n.create_subscription(SpeedAuthorization, "/control/speed_authorization", grants.append, 10)
    mutate = n.create_client(MutateTask, "/aether_task_executor/mutate")
    get = n.create_client(GetTask, "/aether_task_executor/get")
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pending = {}
    reject = False
    delay = None

    # Separate the real Action services so acceptance, cancellation, result and
    # status can be delivered in any order. No real navigator or SDK.
    def server(name, action):
        prefix = "/" + name + "/_action/"
        pub = n.create_publisher(GoalStatusArray, prefix + "status", qos)
        n.create_publisher(action.Impl.FeedbackMessage, prefix + "feedback", 10)

        async def accept(req, reply):
            requests.append(req.goal_id)
            if delay is not None:
                await delay
            reply.accepted = not reject
            reply.stamp = stamp()
            return reply

        def cancel(req, reply):
            canceled.append(req.goal_info.goal_id)
            reply.goals_canceling = [req.goal_info]
            return reply

        async def result(req, reply):
            future = rclpy.task.Future()
            pending[bytes(req.goal_id.uuid)] = future
            reply.status = await future
            return reply

        from rclpy.callback_groups import ReentrantCallbackGroup
        group = ReentrantCallbackGroup()
        n.create_service(action.Impl.SendGoalService, prefix + "send_goal", accept, callback_group=group)
        n.create_service(action.Impl.GetResultService, prefix + "get_result", result, callback_group=group)
        n.create_service(CancelGoal, prefix + "cancel_goal", cancel, callback_group=group)
        return pub

    servers = {1: server("navigate_to_pose", NavigateToPose),
               4: server("navigate_through_poses", NavigateThroughPoses),
               5: server("follow_path", FollowPath)}

    def status(pub, uid, code):
        item = GoalStatus(status=code)
        item.goal_info.goal_id = uid
        pub.publish(GoalStatusArray(status_list=[item]))

    def pump(seconds=.03):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            assert proc.poll() is None
            t = stamp()
            drive.publish(DriveSafety(stamp=t, healthy=True, board_feedback=True, board_online=True,
                                      state_fresh=True, mode_valid=True, automatic_mode=True,
                                      standstill=True, standstill_valid=True))
            last = grants[-1] if grants else SpeedAuthorization()
            ack.publish(ArbiterStatus(stamp=t, lease_epoch=last.lease_epoch, source=last.source,
                                      state=2 if last.source else 0, health_fresh=True,
                                      drive_healthy=True, standstill_confirmed=True))
            ready.publish(Readiness(stamp=t, binding=binding, localization_ready=True, tf_ready=True,
                                    navigation_ready=True, costmap_ready=True))
            holder.publish(ControlLease(stamp=t, revision=1, active=True, **lease))
            for _ in range(5):
                rclpy.spin_once(n, timeout_sec=.004)

    def wait(fn):
        end = time.monotonic() + 4
        while not fn():
            assert time.monotonic() < end, grants[-1:]
            pump()

    def call(client, req):
        wait(client.service_is_ready)
        future = client.call_async(req)
        wait(future.done)
        return future.result()

    def read():
        return call(get, GetTask.Request(vehicle_id=vehicle)).task

    def write(op, rev=1, **fields):
        return call(mutate, MutateTask.Request(vehicle_id=vehicle, operation=op,
                    request_id=str(uuid.uuid4()), expected_revision=rev, **lease, **fields))

    def begin(op):
        extra = {1: {}, 4: dict(goals=[GoalPose(), GoalPose(x_m=1.)]),
                 5: dict(path=[GoalPose(), GoalPose(x_m=1.)])}
        count = len(requests)
        r = write(op, binding=binding, **extra[op])
        assert r.accepted, r
        wait(lambda: len(requests) > count)
        uid = requests[-1]
        if not reject:
            wait(lambda: bytes(uid.uuid) in pending)
            status(servers[op], uid, GoalStatus.STATUS_EXECUTING)
            wait(lambda: read().status == TaskStatus.RUNNING)
        return uid

    def locked():
        pump(.55)
        assert read().reason == "STOP_UNCONFIRMED", read()
        assert grants[-1].source == 0
        assert write(1, binding=binding).error_code == "TASK_BUSY"

    exe = Path(get_package_prefix("aether_task_executor")) / "lib/aether_task_executor/task_executor_node"
    proc = subprocess.Popen([exe, "--ros-args", "-p", f"vehicle_id:={vehicle}",
                             "-p", f"state_file:={root}/state", "-p", "enable_follow_path:=true",
                             "-p", "stop_confirmation_timeout_ms:=300", "-p", "action_response_timeout_ms:=400"])
    try:
        pump(1.2)
        reject = True
        old = begin(1)
        wait(lambda: read().status == TaskStatus.FAILED)
        reject = False
        delay = rclpy.task.Future()
        assert write(1, binding=binding).accepted
        wait(lambda: len(requests) == 2)
        late = requests[-1]
        pump(1.1)
        locked()
        delay.set_result(True)
        delay = None
        wait(lambda: late in canceled and bytes(late.uuid) in pending)
        locked()
        pending[bytes(late.uuid)].set_result(GoalStatus.STATUS_CANCELED)
        wait(lambda: read().status == TaskStatus.FAILED)
        assert not any(g.source for g in grants)
        print("PASS late Goal acceptance after timeout canceled, no grant")
        for op in (1, 4, 5):
            uid = begin(op)
            selected = read()
            assert write(2, selected.revision, task_id=selected.task_id).accepted
            wait(lambda: uid in canceled)
            status(servers[op], old, GoalStatus.STATUS_CANCELED)
            status(servers[op], uid, GoalStatus.STATUS_CANCELED)
            locked()
            pending[bytes(uid.uuid)].set_result(GoalStatus.STATUS_CANCELED)
            wait(lambda: read().status == TaskStatus.CANCELED)
            old = uid
            print("PASS cancel ACK and status do not replace matching Action Result", op)
        uid = begin(1)
        pending[bytes(uid.uuid)].set_result(GoalStatus.STATUS_SUCCEEDED)
        wait(lambda: read().status == TaskStatus.SUCCEEDED)
        print("PASS successful result without terminal status")
        uid = begin(4)
        pending[bytes(uid.uuid)].set_result(GoalStatus.STATUS_UNKNOWN)
        status(servers[4], uid, GoalStatus.STATUS_CANCELED)
        locked()
        print("PASS UNKNOWN remains locked despite terminal status")
    finally:
        proc.terminate()
        proc.wait(timeout=5)
        n.destroy_node()


if __name__ == "__main__":
    if os.getenv("ROS_DOMAIN_ID") != "198" or os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST":
        raise SystemExit("requires isolated ROS domain 198 and LOCALHOST")
    rclpy.init()
    with tempfile.TemporaryDirectory() as root:
        run(root)
    rclpy.shutdown()
