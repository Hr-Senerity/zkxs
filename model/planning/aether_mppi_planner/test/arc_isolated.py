"""Network-isolated MPPI recovery tests. Run one case per disposable container."""

import json, math, time, sys, os, yaml, subprocess
from pathlib import Path
from math import cos, sin
from geometry_msgs.msg import TransformStamped, TwistStamped, PoseStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from tf2_ros import TransformBroadcaster
from nav2_msgs.action import FollowPath
from lifecycle_msgs.srv import ChangeState

if not (
    __debug__
    and os.getenv("ROS_DOMAIN_ID") == "119"
    and os.path.exists("/.dockerenv")
    and os.listdir("/sys/class/net") == ["lo"]
):
    raise SystemExit("Requires an isolated test container, network none, ROS domain 119")
# Reuse the same assertions with distant endpoints and invalid samples.
distant_cases = {
    "far_arc": "straight",
    "far_hit": "obstacle",
    "far_blind": "no_upper",
    "far_backup": "backup",
    "far_backup_hit": "backup_hit",
    "far_backup_gap": "backup_low_gap",
}
moving_cases = {"latewall", "shortwall", "longwall", "twowalls", "fixedwall", "rearwall",
                "rearscan", "farwall", "goalwall", "unknownwall", "cancelwall"}
if (
    len(sys.argv) != 2
    or sys.argv[1] not in moving_cases and distant_cases.get(sys.argv[1], sys.argv[1])
    not in "guard_front guard_outside guard_delayed guard_right guard_rear guard_enclosed backup_front gap_clear gap_hit dense_hit dense_coverage shallow steep tight_block left right straight obstacle swing cancel sudden stale fringe fringe_grid fringe_late fringe_new fringe_unknown fringe_sudden fringe_rear fringe_side fringe_near upper_only low_hit no_upper blind recent rear single multi padding contact near padrear side badgoal padbt padmulti backup backup_over backup_hit backup_sudden backup_low_gap".split()
):
    raise SystemExit("Provide one test case")
base = Path("model/launch/track_launch/robot_core/config/function")
from ament_index_python.packages import get_package_share_directory

cfg = yaml.safe_load(
    (base / "nav2.yaml")
    .read_text()
    .replace(
        "$(find-pkg-share nav2_smac_planner)", get_package_share_directory("nav2_smac_planner")
    )
    .replace("$(find-pkg-share track_launch)", str(base.resolve().parents[2]))
)
distant = sys.argv[1] in distant_cases
scenario = distant_cases.get(sys.argv[1], sys.argv[1])
if scenario in ("blind", "recent", "rear"):
    arc = cfg["controller_server"]["ros__parameters"]["ArcRetreat"]
    arc["require_low_ray_coverage"] = True
    arc["closed_site_recent_track"] = True
fringe = scenario.startswith("fringe")
delayed = scenario in ("fringe_late", "fringe_new", "fringe_unknown", "fringe_sudden")
changed_at = None
dynamic = scenario in moving_cases
wall = None
blocks = 0
started = 0.0
reverse_stopped = None
fixture = dynamic or fringe or scenario in (
    "tight_block",
    "padding",
    "contact",
    "near",
    "padrear",
    "side",
    "badgoal",
    "padbt",
    "padmulti",
)
gc = cfg["global_costmap"]["global_costmap"]["ros__parameters"]
gc["plugins"] = ["inflation_layer"]
gc["track_unknown_space"] = False

cost = cfg["local_costmap"]["local_costmap"]["ros__parameters"]
cost["plugins"] = ["inflation_layer"]
outline = json.loads(cost["footprint"])
pad = cost["footprint_padding"]
front = max(pt[0] for pt in outline) + pad
rear_extent = -min(pt[0] for pt in outline) + pad
right_extent = -min(pt[1] for pt in outline) + pad
half_width = max(abs(pt[1]) for pt in outline) + pad
if fixture:
    for layer in (gc, cost):
        layer["plugins"] = ["static_layer", "inflation_layer"]
        layer["static_layer"] = dict(gc["static_layer"])
        layer["rolling_window"] = False
        layer["track_unknown_space"] = True
if delayed:
    cost["static_layer"]["map_topic"] = "/delayed_local"
yaml.safe_dump(cfg, open("bt.yaml", "w"))
yaml.safe_dump(
    {k: cfg[k] for k in ["controller_server", "local_costmap"]}, open("controller.yaml", "w")
)
proc = subprocess.Popen(
    [
        "ros2",
        "run",
        "nav2_controller",
        "controller_server",
        "--ros-args",
        "--params-file",
        "controller.yaml",
        "-r",
        "cmd_vel:=/navigation/internal/controller",
    ],
    stdout=open("server.log", "w"),
    stderr=subprocess.STDOUT,
)
rclpy.init()
n = rclpy.create_node("offline_test")
if fixture:
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import QoSProfile, DurabilityPolicy

    mp = n.create_publisher(
        OccupancyGrid, "/map", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    )
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.header.stamp = n.get_clock().now().to_msg()
    grid.info.resolution = 0.05
    grid.info.width = grid.info.height = 200
    grid.info.origin.position.x = grid.info.origin.position.y = -5.0
    grid.info.origin.orientation.w = 1.0
    grid.data = [0] * 40000
    col, row = {"contact": (105, 100), "side": (100, 104), "badgoal": (124, 114)}.get(
        scenario, (106, 100)
    )
    if fringe:
        # 5 cm cell at (0.375, -0.075) in the field observation.
        col, row = 107, 98
    if not dynamic:
        grid.data[200 * row + col] = 100
    if scenario == "fringe_grid" or delayed:
        # Entire square of the rear corner cell, including the 4 cm reserve.
        grid.data[200 * 95 + 89] = 100
    if scenario == "tight_block":
        grid.data[200 * 100 + 91] = 100
    mp.publish(grid)
    if delayed:
        lp = n.create_publisher(
            OccupancyGrid, "/delayed_local", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )
        grid.data[200 * row + col] = 0
        lp.publish(grid)
state = n.create_client(ChangeState, "/controller_server/change_state")
ac = ActionClient(n, FollowPath, "/follow_path")
odom = n.create_publisher(Odometry, "/odom", 10)
tf = TransformBroadcaster(n)
x = y = yaw = v = w = moved = 0.0
if fringe:
    yaw = 0.0005 if delayed else -0.05
    y = -0.0015
last = time.monotonic()
history = []
gap_at = None
resumed_scan = None


def cmd(m):
    global v, w, hold, changed_at
    v, w = m.twist.linear.x, m.twist.angular.z
    if v < 0.0 and mode in ("single", "multi"):
        hold = False
    history.append((time.monotonic(), v, w, x, y, yaw))
    if delayed and v < 0.0 and changed_at is None:
        changed_at = time.monotonic()
        grid.header.stamp = n.get_clock().now().to_msg()
        if mode == "fringe_unknown":
            grid.data[200 * row + 106] = -1  # unknown at 0.30 m, in the uncertainty band
        else:
            grid.data[200 * row + col] = 100
        lp.publish(grid)


n.create_subscription(TwistStamped, "/navigation/internal/controller", cmd, 10)
hold = not dynamic


def step():
    global x, y, yaw, last, moved
    now = time.monotonic()
    dt = min(now - last, 0.04)
    last = now
    # Simulate a drivetrain delay so the next 5 Hz grid update arrives
    # before the vehicle clears the front probe band.
    starting = delayed and changed_at is not None and now - changed_at < 0.25
    if not hold and not starting:
        x += cos(yaw) * dt * v
        y += sin(yaw) * dt * v
        yaw += w * dt
        moved += dt * abs(v)
    t = TransformStamped()
    t.header.stamp = n.get_clock().now().to_msg()
    t.header.frame_id = "map"
    t.child_frame_id = "base_link"
    t.transform.translation.x = x
    t.transform.translation.y = y
    t.transform.rotation.z = sin(yaw / 2)
    t.transform.rotation.w = cos(yaw / 2)
    tf.sendTransform(t)
    o = Odometry()
    o.header = t.header
    o.pose.pose.position.x = x
    o.pose.pose.position.y = y
    o.pose.pose.orientation = t.transform.rotation
    o.child_frame_id = t.child_frame_id
    o.twist.twist.linear.x = v if not hold and not starting else 0.0
    o.twist.twist.angular.z = w if not hold else 0.0
    odom.publish(o)


n.create_timer(0.015, step)


def wait(f, dt=6):
    rclpy.spin_until_future_complete(n, f, timeout_sec=dt)
    assert f.done(), "timeout"
    return f.result()


assert state.wait_for_service(timeout_sec=8)
for i in (1, 3):
    req = ChangeState.Request()
    req.transition.id = i
    assert wait(state.call_async(req)).success
from nav2_msgs.action import NavigateToPose, NavigateThroughPoses

for pkg, server in [
    ("nav2_planner", "planner_server"),
    ("nav2_behaviors", "behavior_server"),
    ("nav2_bt_navigator", "bt_navigator"),
]:
    subprocess.Popen(
        [
            "ros2",
            "run",
            pkg,
            server,
            "--ros-args",
            "--params-file",
            "bt.yaml",
            "-r",
            "cmd_vel:=/navigation/internal/behavior" if server == "behavior_server" else "cmd_vel:=/unused",
        ],
        stdout=open(server + ".log", "w"),
        stderr=subprocess.STDOUT,
    )
for server in ["planner_server", "behavior_server", "bt_navigator"]:
    state = n.create_client(ChangeState, "/" + server + "/change_state")
    assert state.wait_for_service(timeout_sec=8)
    for i in (1, 3):
        req = ChangeState.Request()
        req.transition.id = i
        print(server, i)
        assert wait(state.call_async(req), 15).success
from nav2_msgs.action import ComputePathToPose
from tf2_ros import StaticTransformBroadcaster
from sensor_msgs.msg import PointCloud2, PointField
from rclpy.duration import Duration
import struct

mode = "single" if dynamic else {"padbt": "single", "padmulti": "multi"}.get(scenario, scenario)
st = StaticTransformBroadcaster(n)
b = TransformStamped()
b.header.stamp = n.get_clock().now().to_msg()
b.header.frame_id = "base_link"
b.child_frame_id = "lidar_link"
b.transform.rotation.w = 1.0
b.transform.translation.z = 0.33
st.sendTransform(b)
pub = n.create_publisher(PointCloud2, "/lidar/points_raw", 10)
filtered = n.create_publisher(PointCloud2, "/lidar/points_filtered", 10)
heights = [0.0, -0.8, -0.48]
if mode in ("upper_only", "low_hit", "blind", "recent", "backup_low_gap"):
    heights = [0.0]
elif mode == "no_upper":
    heights = [1.3]  # Beams rise above the monitored band before reaching the body edge.
radius = 20.0 if distant else 1.3
rays = b"".join(
    struct.pack("fff", radius * cos(i * math.pi / 360), radius * sin(i * math.pi / 360),
                z * (radius / 1.3))
    for z in heights
    for i in range(720)
    if z == 0 or mode != "rear" or cos(i * math.pi / 360) > -0.82
)


if distant:
    rays += struct.pack("fff", math.nan, 0., 0.) * 512 + bytes(12 * 512)
if mode in ("gap_clear", "gap_hit", "dense_hit"):
    rays *= 40  # 86,400 endpoints, the Airy frame size on vehicle 229.
if mode == "dense_coverage":
    # Every seventh ray misses the upper band. Full traversal is needed.
    rays = b"".join(
        struct.pack("fff", 1.3 * cos(i * math.pi / 360), 1.3 * sin(i * math.pi / 360),
                    1.3 if i % 7 == 0 else 0.0)
        for i in range(30240)
    )


def scan():
    global gap_at, resumed_scan
    if mode in ("gap_clear", "gap_hit") and x < -0.035 and resumed_scan is None:
        if gap_at is None:
            gap_at = time.monotonic()
        # Withhold frames until the controller has actually commanded zero.
        if v != 0.0 or w != 0.0:
            return
        resumed_scan = time.monotonic()
    if mode == "stale" and x < -0.035:
        return
    c = PointCloud2()
    c.header.frame_id = "lidar_link"
    c.header.stamp = (n.get_clock().now() - Duration(seconds=0.04)).to_msg()
    c.fields = [PointField(name=a, offset=i * 4, datatype=7, count=1) for i, a in enumerate("xyz")]
    c.height = 1
    d = rays
    if mode == "guard_enclosed":
        # Captured body-coordinate returns re-expressed in the fixture sensor frame.
        d += Path(os.environ["ENCLOSURE_POINTS"]).read_bytes()
    if mode in ("guard_front", "backup_front") or (mode == "guard_delayed" and x < -.035):
        d += struct.pack("fff", front - .001, 0., -.17)
    if mode == "guard_outside":
        d += struct.pack("fff", front + .001, 0., -.17)
    if mode == "guard_right":
        d += struct.pack("fff", 0., -right_extent + .001, -.17)
    if mode == "guard_rear":
        d += struct.pack("fff", -rear_extent + .001, 0., -.17)
    if mode == "dense_hit" or (mode == "gap_hit" and resumed_scan is not None):
        # Force a hit between coverage probes. All raw hits must still count.
        assert (len(d) // 12) % 7 != 0
        d += struct.pack("fff", -0.37, 0.0, -0.17)
    if mode in ("obstacle", "low_hit", "backup_hit") or (
        mode in ("sudden", "backup_sudden") and x < -0.035
    ):
        d += struct.pack("fff", -0.37, 0.0, -0.17)
    if dynamic:
        if wall is not None:
            for i in range(-18, 19):
                dx, dy = wall - x, .05 * i - y
                d += struct.pack("fff", cos(yaw)*dx + sin(yaw)*dy, cos(yaw)*dy - sin(yaw)*dx, -.17)
            if scenario == "rearscan":
                d += struct.pack("fff", -.39, 0., -.17)
    elif fringe:
        dx, dy = 0.375 - x, -0.075 - y
        if mode == "fringe_new" and changed_at is None:
            dx += 0.10  # No initial raw return in the later occupied cell.
        if mode == "fringe_sudden" and x < -0.035:
            d += struct.pack("fff", -0.37, 0.0, -0.17)
        d += struct.pack("fff", cos(yaw)*dx + sin(yaw)*dy, cos(yaw)*dy - sin(yaw)*dx, -0.17)
        if mode == "fringe_rear":
            d += struct.pack("fff", -0.37, 0.0, -0.17)
        if mode == "fringe_side":
            d += struct.pack("fff", -0.07, 0.215, -0.17)
        if mode == "fringe_near":
            d += struct.pack("fff", front - .001, 0.0, -0.17)
    elif fixture and mode not in ("badgoal", "side", "contact"):
        dx, dy = (front - .001 if mode == "near" else front + .04) - x, 0.025 - y
        d += struct.pack("fff", cos(yaw)*dx + sin(yaw)*dy, cos(yaw)*dy - sin(yaw)*dx, -0.17)
    if mode == "padrear":
        d += struct.pack("fff", -0.37, 0.0, -0.17)
    if mode == "swing":
        d += struct.pack("fff", 0.055, 0.262, -0.17)
    c.width = len(d) // 12
    c.point_step = 12
    c.row_step = len(d)
    c.is_dense = True
    from array import array
    c.data = array("B", d)
    pub.publish(c)
    if fixture:
        filtered.publish(c)


n.create_timer(0.055, scan)

if mode.startswith("backup"):
    from nav2_msgs.action import BackUp

    n.create_subscription(TwistStamped, "/navigation/internal/behavior", cmd, 10)
    hold = False
    ac = ActionClient(n, BackUp, "/backup")
    assert ac.wait_for_server(timeout_sec=6)
    until = time.monotonic() + 0.65
    while time.monotonic() < until:
        rclpy.spin_once(n, timeout_sec=0.02)
    goal = BackUp.Goal()
    goal.target.x = -0.18
    goal.speed = 0.061 if mode == "backup_over" else 0.06
    goal.time_allowance.sec = 5
    h = wait(ac.send_goal_async(goal))
    assert h.accepted
    res = wait(h.get_result_async(), 8)
    # The action result and final zero travel over separate DDS streams.
    deadline = time.monotonic() + 0.12
    while (not history or v or w) and time.monotonic() < deadline:
        rclpy.spin_once(n, timeout_sec=0.005)
    json.dump(history, open(mode + ".json", "w"))
    peak = max((-q[1] for q in history), default=0.0)
    print(mode, res.status, res.result.error_code, x, "reverse peak", peak)
    assert v == w == 0.0 and history
    assert all(-0.060001 <= q[1] <= 0.0 and q[2] == 0.0 for q in history)
    if mode == "backup":
        assert res.status == 4 and -0.19 <= x <= -0.17 and 0 < peak <= 0.060001
        for _, vx, _, px, _, _ in history:
            if vx < 0.0:
                assert -0.5 * vx + vx * vx / 0.60 <= 0.18 + px + 0.003
    elif mode == "backup_sudden":
        assert res.status == 6 and res.result.error_code == BackUp.Result.COLLISION_AHEAD
        assert -0.1 < x < -0.03
    else:
        assert res.status == 6 and x == peak == 0.0
        expected = BackUp.Result.INVALID_INPUT if mode == "backup_over" else BackUp.Result.COLLISION_AHEAD
        assert res.result.error_code == expected
elif mode in ("single", "multi"):
    cls, action = (
        (NavigateToPose, "navigate_to_pose")
        if mode == "single"
        else (NavigateThroughPoses, "navigate_through_poses")
    )
    ac = ActionClient(n, cls, "/" + action)
    assert ac.wait_for_server(timeout_sec=6)

    def point(px, py):
        t = PoseStamped()
        t.header.frame_id = "map"
        t.pose.position.x = px
        t.pose.position.y = py
        t.pose.orientation.w = 1.0
        return t

    g = cls.Goal()
    if mode == "single":
        g.pose = point(2., 0.) if dynamic else point(1.25, 0.64)
    else:
        g.poses = [point(1.3, -0.63), point(2.15, -0.70)]
    if dynamic:
        # Introduce a full-width wall only after commanded forward travel.
        # The goal stays in place. A checked stop must not imply goal success.
        def change_scene():
            global wall, blocks, started, reverse_stopped
            now = time.monotonic()
            if wall is None and blocks < (2 if scenario == "twowalls" else 1) and x >= .17 + blocks * .65:
                blocks += 1
                started = now
                wall = 1.50 if scenario == "farwall" else .75 + (blocks - 1) * .65
                for j in range(200):
                    grid.data[200 * j + round(100 + wall * 20)] = 100
                    if scenario in ("rearwall", "unknownwall"):
                        grid.data[200 * j + 95] = -1 if scenario == "unknownwall" else 100
                if scenario == "goalwall":
                    grid.data[200 * 100 + 140] = 100
                print("blocked", wall, x, now)
            elif wall is not None:
                if scenario == "cancelwall" and now - started >= 1.20:
                    wall = None
                    h.cancel_goal_async()
                    return
                remove = scenario == "shortwall" and now - started > .95
                if scenario == "latewall" and v == w == 0. and any(q[1] < -.02 for q in history):
                    if reverse_stopped is None:
                        reverse_stopped = now
                    remove = now - reverse_stopped > 1.05
                if not remove and not (scenario in ("twowalls", "longwall", "goalwall") and v < -.02):
                    return
                wall = None
                grid.data = [0] * 40000
                print("clear", x, now)
            else:
                return
            grid.header.stamp = n.get_clock().now().to_msg()
            mp.publish(grid)

        n.create_timer(.025, change_scene)
    h = wait(ac.send_goal_async(g))
    assert h.accepted
    res = wait(h.get_result_async(), 40)
    json.dump(history, open(mode + ".json", "w"))
    print(mode, res.status, res.result, x, y, yaw)
    rev = [i for i, cmd in enumerate(history) if cmd[1] < 0.0]
    print(
        "reverse samples",
        len(rev),
        "peak",
        min(q[1] for q in history),
        "yaw",
        max([abs(history[i][2]) for i in rev] or [0]),
    )
    if dynamic:
        assert v == w == 0. and any(q[1] > .01 for q in history)
        assert blocks == (2 if scenario == "twowalls" else 1)
        sessions = []
        for i in rev:
            assert -.60001 <= history[i][1] < 0.0 and abs(history[i][2]) <= .16001
            if not sessions or any(h[1] > 0. for h in history[sessions[-1][-1]:i]):
                sessions.append([])
            sessions[-1].append(i)
        for session in sessions:
            a, b = session[0], session[-1]
            assert history[a][0] - max(h[0] for h in history[:a] if h[1] > 0.) > .15
            assert .04 < history[a][3] - history[b+1][3] <= .30001
            following = [h for h in history[b+1:] if h[1] > 0]
            assert not following or following[0][0] - history[b][0] > .15
        planner_log = Path("planner_server.log").read_text()
        if scenario in ("latewall", "longwall", "twowalls", "goalwall", "fixedwall"):
            assert len(sessions) == blocks and "SingleExit checked intermediate stop" in planner_log
        else:
            assert not sessions
        if scenario in ("latewall", "shortwall", "longwall", "twowalls", "goalwall"):
            assert res.status == 4 and math.hypot(x-2., y) <= .15
        elif scenario == "cancelwall":
            assert res.status == 5
        else:
            assert res.status == 6
        print("PASS", scenario, "reverse actions", len(sessions), "terminal", res.status)
        sys.exit(0)
    assert res.status == 4 and rev
    if fixture:
        assert -0.120001 <= min(q[1] for q in history) < -0.06
        assert all(abs(history[i][2]) <= 0.16001 for i in rev)
    else:
        assert max(abs(history[i][2]) for i in rev) > 0.03
    assert any(q[1] > 0.0 for q in history[rev[-1] :])
    j = next(i for i in range(rev[-1] + 1, len(history)) if history[i][1] > 0.0)
    assert (
        all(q[1] == 0.0 for q in history[rev[-1] + 1 : j])
        and history[j][0] - history[rev[-1]][0] > 0.14
    )
    print("zero gap", history[j][0] - history[rev[-1]][0])
else:
    planner = ActionClient(n, ComputePathToPose, "/compute_path_to_pose")
    assert planner.wait_for_server(timeout_sec=5)

    def spin(dt):
        end = time.monotonic() + dt
        while time.monotonic() < end:
            rclpy.spin_once(n, timeout_sec=0.01)

    if mode in ("recent", "rear"):
        x = -0.38
        v = 0.20
        hold = False
        spin(1.9)
        v = 0.0
    hold = False
    spin(0.45)
    g = ComputePathToPose.Goal()
    g.planner_id = "ReverseExit"
    g.goal.header.frame_id = "map"
    g.goal.pose.position.x = 1.2
    sign = -1 if mode == "right" else 0 if mode in ("straight", "recent", "guard_outside") else 1
    g.goal.pose.position.y = sign * {"shallow": 0.12, "steep": 1.50}.get(mode, 0.70)
    g.goal.pose.orientation.w = 1.0
    plan = wait(wait(planner.send_goal_async(g)).get_result_async())
    print(mode, "planner", plan.status, plan.result.error_code, len(plan.result.path.poses))
    if mode in ("contact", "side", "badgoal", "tight_block"):
        print(plan.result.error_msg)
        assert plan.status == 6 and not plan.result.path.poses and x == 0.0
        sys.exit(0)
    assert plan.status == 4 and 6 <= len(plan.result.path.poses) <= 17
    points = [v.pose.position for v in plan.result.path.poses]
    segments = [math.hypot(a.x-b.x, a.y-b.y) for a,b in zip(points, points[1:])]
    distance = sum(segments)
    assert max(segments) <= .020001 and .084 < distance <= .300001
    print("reference length", distance)
    start_x, start_y, start_yaw = x, y, yaw
    g = FollowPath.Goal()
    g.path = plan.result.path
    g.controller_id = "ArcRetreat"
    g.goal_checker_id = "arc_goal"
    g.progress_checker_id = "progress_checker"
    turn = 2 * math.asin(g.path.poses[-1].pose.orientation.z) - yaw
    print("plan yaw", turn)
    assert abs(turn) <= min(.40001, 1.551 * distance)
    if mode in ("left", "right", "upper_only", "steep", "shallow"):
        assert turn * sign > 0.05
    if mode == "straight":
        assert abs(turn) < 0.001
    if mode == "steep":
        assert distance > .25
    if mode == "padding":
        assert abs(turn) > .05
    history.clear()
    h = wait(ac.send_goal_async(g))
    assert h.accepted
    f = h.get_result_async()
    cancel = False
    start = time.monotonic()
    while not f.done() and time.monotonic() - start < 8:
        rclpy.spin_once(n, timeout_sec=0.025)
        if mode == "cancel" and x < -0.035 and not cancel:
            h.cancel_goal_async()
            cancel = True
    assert f.done()
    spin(0.18)
    res = f.result()
    print(
        "result",
        res.status,
        res.result.error_code,
        res.result.error_msg,
        "xy yaw",
        round(x, 4),
        round(y, 4),
        round(yaw, 4),
        "end",
        v,
        w,
    )
    json.dump(history, open(mode + ".json", "w"))
    peak = max((-q[1] for q in history), default=0.0)
    print("reverse peak", peak)
    assert all(-0.120001 <= q[1] <= 0.0 and abs(q[2]) <= 0.16001 for q in history)
    assert all(math.hypot(q[3]-start_x, q[4]-start_y) <= .300001 for q in history)
    travelled = sum(math.hypot(q[3] - r[3], q[4] - r[4])
                    for q, r in zip(history, history[1:]))
    assert travelled <= .300001
    if mode in ("straight", "left", "right", "recent", "rear", "padding", "fringe"):
        assert peak > 0.06
    if mode == "upper_only":
        assert peak == 0.0
    assert v == w == 0.0
    if mode in ("padding", "fringe") and res.status == 4:
        for _, _, _, px, py, angle in history:
            # Neither front corner may swing toward the initial obstacle.
            gap = (px-start_x)*cos(start_yaw) + (py-start_y)*sin(start_yaw)
            gap += front*(cos(angle-start_yaw)-1) + half_width*abs(sin(angle-start_yaw))
            assert gap <= .001
    if mode in ("gap_clear", "gap_hit"):
        assert gap_at is not None and resumed_scan is not None and resumed_scan > gap_at
        assert "Discarding retreat command" in Path("server.log").read_text()
        assert any(q[1] == q[2] == 0.0 and gap_at <= q[0] <= resumed_scan for q in history)
        after = [q for q in history if q[0] >= resumed_scan]
        if mode == "gap_hit":
            assert res.status == 6 and after and all(q[1] == q[2] == 0.0 for q in after)
            assert "Live obstacle in retreat sweep" in Path("server.log").read_text()
        else:
            assert res.status == 4 and any(q[1] < 0.0 for q in after)
            assert math.hypot(x - points[-1].x, y - points[-1].y) <= .03001
    elif delayed:
        assert changed_at is not None and all(q[2] == 0.0 for q in history)
        if mode in ("fringe_late", "fringe_new"):
            # Both versions of the distant measurement lie beyond the swept rectangle.
            assert res.status == 4 and math.hypot(x-points[-1].x,y-points[-1].y) <= .03001 and peak > .06
        else:
            assert res.status == 6 and res.result.error_code == 100
            reason = {
                "fringe_unknown": "Retreat grid occupied or unknown",
                "fringe_sudden": "Live obstacle in retreat sweep",
            }[mode]
            assert reason in Path("server.log").read_text()
            assert (-0.09 < x < -0.03) if mode == "fringe_sudden" else abs(x) < 0.01
    elif mode in ("guard_outside", "dense_coverage", "shallow", "steep", "left", "right", "straight", "recent", "rear", "padding", "fringe", "fringe_grid"):
        assert res.status == 4 and math.hypot(x-points[-1].x, y-points[-1].y) <= .03001
        assert abs(yaw - start_yaw - turn) <= 0.15
        if abs(turn) > .15:
            assert (yaw-start_yaw)*turn > 0 and abs(yaw-start_yaw) > .06
        if mode == "fringe_grid":
            assert distance < .18
        moving = [q[0] for q in history if q[1] < 0.0]
        assert moving[0] - start > 0.125 and time.monotonic() - moving[-1] > 0.31
    elif mode in ("sudden", "guard_delayed", "cancel", "stale"):
        assert res.status == (5 if mode == "cancel" else 6) and -0.09 < x < -0.03
    else:
        assert res.status == 6 and res.result.error_code == 103 and x == 0.0
        reason = {
            "fringe_rear": "Live obstacle in retreat sweep",
            "fringe_side": "Raw obstacle inside calibrated body guard",
            "guard_front": "Raw obstacle inside calibrated body guard",
            "guard_enclosed": "Raw obstacle inside calibrated body guard",
            "guard_right": "Raw obstacle inside calibrated body guard",
            "guard_rear": "Raw obstacle inside calibrated body guard",
            "fringe_near": "Raw obstacle inside calibrated body guard",
            "upper_only": "Unobserved retreat outside recent track",
            "blind": "Unobserved retreat outside recent track",
            "obstacle": "Live obstacle in retreat sweep",
            "low_hit": "Live obstacle in retreat sweep",
            "dense_hit": "Live obstacle in retreat sweep",
            "no_upper": "Rear or side ray coverage missing",
        }.get(mode)
        if reason:
            assert peak == 0.0 and reason in Path("server.log").read_text()
n.destroy_node()
rclpy.shutdown()
