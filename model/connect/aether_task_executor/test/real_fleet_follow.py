"""Run inside the sourced Jetson core overlay from the repo root, domain 197 only.

Launches the project's Nav2, arbiter and executor against synthetic stationary
inputs. Check the actual planner endpoint and ROS action goal IDs, then stop
refreshing references while lease and readiness remain healthy.
"""
from contextlib import ExitStack
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import uuid

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import StaticTransformBroadcaster
from aether_task_executor.msg import ControlLease, GoalPose, MapBinding, Readiness, TaskStatus
from aether_task_executor.srv import FleetFollow
from aether_velocity_arbiter.msg import DriveSafety, SpeedAuthorization


def stop(child):
    if child.poll() is not None:
        return
    os.killpg(child.pid, signal.SIGINT)
    try:
        child.wait(timeout=8)
    except subprocess.TimeoutExpired:
        os.killpg(child.pid, signal.SIGKILL)
        child.wait(timeout=3)


def main():
    if os.environ.get("ROS_DOMAIN_ID") != "197" or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST":
        raise SystemExit("Requires dedicated ROS_DOMAIN_ID=197 and ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
    directory = Path(tempfile.mkdtemp(prefix="aether-real-follow-", dir="/tmp"))
    print("Fixture logs:", directory, flush=True)
    nav = Path("model/launch/track_launch/robot_core/launch/function/navigation.launch.py").resolve(strict=True)
    os.environ["ROS_LOG_DIR"] = str(directory / "ros")
    with ExitStack() as cleanup:
        rclpy.init()
        cleanup.callback(rclpy.shutdown)
        node = rclpy.create_node("fleet_follow_real_probe")
        cleanup.callback(node.destroy_node)
        def spin(duration):
            end = time.monotonic() + duration
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=.01)
        spin(1)
        if set(node.get_node_names()) - {node.get_name(), "_ros2cli_daemon_197"}:
            raise RuntimeError("Domain already in use; refusing to start")

        def launch(label, *command):
            log = cleanup.enter_context((directory / (label + ".log")).open("w"))
            child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            cleanup.callback(stop, child)
            return child
        transient = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        grid_pub = node.create_publisher(OccupancyGrid, "/map", transient)
        odom_pub = node.create_publisher(Odometry, "/odom", 10)
        ready_pub = node.create_publisher(Readiness, "/task_executor/readiness", 10)
        lease_pub = node.create_publisher(ControlLease, "/task_executor/control_lease", 10)
        drive_pub = node.create_publisher(DriveSafety, "/control/drive_safety", 10)
        static = StaticTransformBroadcaster(node)
        def transform(parent, child):
            t = TransformStamped()
            t.header.stamp = node.get_clock().now().to_msg()
            t.header.frame_id, t.child_frame_id = parent, child
            t.transform.rotation.w = 1.
            return t
        static.sendTransform([transform("map", "odom"), transform("odom", "base_link"),
                              transform("base_link", "lidar_link")])
        grid = OccupancyGrid()
        grid.header.frame_id = "map"
        grid.header.stamp = node.get_clock().now().to_msg()
        grid.info.width = grid.info.height = 200
        grid.info.resolution = .05
        grid.info.origin.position.x = grid.info.origin.position.y = -5.
        grid.info.origin.orientation.w = 1.
        grid.data = [0] * 40000
        grid_pub.publish(grid)
        binding = MapBinding(kind=MapBinding.LOCALIZATION_SESSION, localization_session_id="test", coordinate_epoch=1)
        def inputs():
            stamp = node.get_clock().now().to_msg()
            odom = Odometry()
            odom.header.frame_id, odom.child_frame_id, odom.header.stamp = "odom", "base_link", stamp
            odom.pose.pose.orientation.w = 1.
            odom_pub.publish(odom)
            drive_pub.publish(DriveSafety(stamp=stamp, healthy=True, standstill=True,
                                         board_feedback=True, board_online=True, state_fresh=True,
                                         mode_valid=True, automatic_mode=True, standstill_valid=True,
                                         remote_estop_valid=True, body_estop_config_known=True,
                                         chassis_fault_valid=True))
            ready_pub.publish(Readiness(stamp=stamp, binding=binding, localization_ready=True,
                                        costmap_ready=True, tf_ready=True, navigation_ready=True))
            lease_pub.publish(ControlLease(stamp=stamp, active=True, principal="probe",
                                          lease_id="probe-lease", lease_epoch=1, revision=1))
        node.create_timer(.035, inputs)
        tasks, plans, grants, action_states = [], [], [], {}
        node.create_subscription(TaskStatus, "/task_executor/status", tasks.append, transient)
        node.create_subscription(NavPath, "/plan",
            lambda p: plans.append(p.poses[-1].pose.position) if p.poses else None, 10)
        node.create_subscription(SpeedAuthorization, "/control/speed_authorization", grants.append, 10)
        def on_action(msg):
            for entry in msg.status_list:
                action_states[bytes(entry.goal_info.goal_id.uuid)] = entry.status
        node.create_subscription(GoalStatusArray, "/navigate_to_pose/_action/status", on_action, transient)
        state = directory / "tasks.cbor"
        launch("arbiter", "ros2", "launch", "aether_velocity_arbiter", "velocity_arbiter.launch.py")
        launch("executor", "ros2", "run", "aether_task_executor", "task_executor_node", "--ros-args",
               "-p", "vehicle_id:=probe-car", "-p", "enable_fleet_follow:=true", "-p", "state_file:="+str(state))
        launch("nav2", "ros2", "launch", str(nav))
        srv = node.create_client(FleetFollow, "/aether_task_executor/fleet_follow")
        lifecycle = node.create_client(GetState, "/bt_navigator/get_state")
        sequence = 0
        task_id = ""
        def send(operation, x, y):
            nonlocal sequence
            sequence += 1
            req = FleetFollow.Request(
                operation=operation, vehicle_id="probe-car", principal="probe", request_id=str(uuid.uuid4()),
                lease_id="probe-lease", task_id=task_id, fleet_session_id="probe-fleet",
                lease_epoch=1, expected_revision=1, leader_epoch=1, registration_revision=1,
                reference_version=1, reference_seq=sequence, binding=binding, ttl_ms=600,
                expires_at_unix_ms=int(time.time()*1000)+600, goal=GoalPose(x_m=x,y_m=y,yaw_rad=0.))
            future = srv.call_async(req)
            deadline = time.monotonic()+3
            while not future.done() and time.monotonic() < deadline:
                spin(.01)
            assert future.done(), "executor failed to reply"
            return future.result()
        deadline = time.monotonic()+65
        while time.monotonic() < deadline:
            spin(.15)
            if srv.service_is_ready() and lifecycle.service_is_ready():
                phase = lifecycle.call_async(GetState.Request())
                while not phase.done() and time.monotonic() < deadline:
                    spin(.02)
                if not phase.done() or phase.result().current_state.label != "active":
                    continue
                reply = send(FleetFollow.Request.START, 1.2, 0.)
                if reply.accepted:
                    task_id = reply.task.task_id
                    break
                assert reply.error_code in ("NOT_READY", "LEASE_EXPIRED"), reply.error_code
        assert task_id, "Nav2/arbiter/executor not ready"
        def reach_plan(x, y):
            end = time.monotonic()+5
            while time.monotonic() < end:
                reply = send(FleetFollow.Request.UPDATE, x, y)
                assert reply.accepted, reply.error_code
                spin(.11)
                if any(math.hypot(point.x-x, point.y-y)<.15 for point in plans):
                    return
            raise AssertionError(("missing planned endpoint", x, y))
        reach_plan(1.2, 0.)
        reach_plan(.65, .85)
        assert len(action_states)==1, action_states
        assert any(grant.source==SpeedAuthorization.NAVIGATION for grant in grants)
        spin(3)
        assert len(action_states)==1 and list(action_states.values())==[GoalStatus.STATUS_CANCELED], action_states
        assert tasks[-1].status==TaskStatus.BLOCKED and tasks[-1].reason=="REFERENCE_EXPIRED", tasks[-1]
        assert grants[-1].source==SpeedAuthorization.NONE
        late = send(FleetFollow.Request.UPDATE, .8, .8)
        assert not late.accepted
        print("PASS real Nav2 plans reached both distinct endpoints on one NavigateToPose Goal; "
              "silencing references canceled that Goal, revoked NAVIGATION and blocked implicit revival.", flush=True)


if __name__ == "__main__":
    main()
