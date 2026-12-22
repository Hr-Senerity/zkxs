# Track MPPI

The forward FollowPath plugin loads the vendored Jazzy DiffDrive MPPI controller.
Both behavior trees and fixed routes keep their existing action ID. An ordered
map-frame window limits projection at crossings and keeps HotGoalChecker closed
until the last leg. The native optimizer is reset at action boundaries only.

At 15 Hz the optimizer samples 600 trajectories over 19 steps. The minimum
speed is zero on the normal navigation channel. Only the separate recovery
controller may request reverse motion in the navigation trees. Collision scoring uses the padded footprint.
After filtering, a constant-twist 1.5 s footprint sweep checks the actual
command, including pivots. Resume after a collision stop requires a fresh scan
and stable command through the shared controller guard. A 5 s progress timeout
returns a blocked trajectory to the task or behavior tree.

Build nav2_mppi_controller and zkxs_mppi_planner in the robot_core image.
Run colcon test --packages-select zkxs_mppi_planner with BUILD_TESTING enabled.
When tuning, test single and through-poses BTs, closed and crossing routes, and
a fully obstructed route in a network-isolated ROS domain before driving.

## Single-goal obstacle handling

TrackRoute keeps the active path separate from pending plans. A failed
refresh can continue on the moving route for up to 0.5 s only after a
fresh progress and path check. When travel is blocked it cancels tracking,
waits for fresh stationary odometry and replans at roughly 0.2 s intervals.
Before resuming it requires 0.6 s of valid paths with the initial heading
within 0.35 rad of the reference. The 5.5 s hold deadline counts from
measured motion. It leaves the independent 6 s arbiter pause limit intact.
A sustained obstruction can hand off to a checked retreat after about 2.75 s
of standstill. Short-lived openings cannot renew the hold deadline.

SingleExit prefers a reverse prefix joined to a checked forward route.
If no complete route is confirmed it requires a local mapped obstacle near
the front, a checked reverse sweep, a clear intermediate pose and 4 cm of
additional reserve. It never clears the original goal or marks it reached.
After ArcRetreat confirms standstill, replan from the measured pose to the
original goal with a 4.4 s stationary replan window. The multi-goal tree still uses
ReverseExit with a full continuation.

The single-goal tree permits at most two recovery cycles. A second check
requires 0.12 m of travel or 0.35 rad of turn since the preceding recovery
ended, or at least four changed known lethal/free classifications in a fresh
local grid near the vehicle. This comparison cannot authorize motion.
The controller rechecks live scans, wheel odometry and the costmap.
Each arc is limited to 0.30 m, hence at most 0.60 m per single-goal session.

Run test/arc_isolated.py in separate network-disabled domain 119 containers.
shortwall clears before recovery. longwall, latewall, goalwall and twowalls
exercise intermediate stops and eventual arrival. fixedwall stays blocked.
rearwall, rearscan, unknownwall and farwall must not produce reverse commands.
cancelwall requires a cancelled result and zero final velocity.

## Short reverse recovery

Both recovery planners sample straight and curved paths.
Each chooses a reference length between 0.085 and 0.30 m from the available
space, goal distance and bearing. The search includes the desired heading
and a spread of curvatures up to 1.55 rad/m, with at most 0.40 rad of turn.
Both check the entire reverse footprint and an extra 0.04 m of clearance.
ReverseExit also requires the complete forward continuation for the leg. In tight quarters it
prefers small corner swings to leave room for the next turn. Only the
reverse prefix goes to ArcRetreat. The prefix is one recovery action.

ArcRetreat validates the reference geometry and uses the native MPPI
optimizer for the commands. A straight reference holds zero yaw rate.
The limits are 0.60 m/s in reverse, 0.16 rad/s of yaw and 5 s per action.
The controller checks fresh scans and wheel odometry, the padded sweep
including swinging corners, and the stopping arcs of measured and requested
motion. It commands zero until measured standstill at both ends. A rejected
sweep before motion permits replanning in place. Braking uses 0.30 m/s²
and a 0.50 s delay allowance. At 0.60 m/s this model requires 0.90 m to
stop, so a 0.30 m path cannot reach the speed ceiling from rest.

ArcRetreat checks the age of the LiDAR frame before and after computing
each command. A frame nearing expiry can be replaced during the first
46 ms of the control cycle. A nonzero command always requires a scan
within 250 ms and wheel odometry within 200 ms. If the scan expires,
the controller outputs zero and waits up to 160 ms for a newer frame.
A fresh cycle repeats the checks. Persistent loss aborts the action.
Only wheel motion invalidates accumulated standstill time during this wait.
The original five-second action deadline still applies.

Every raw return is checked for obstacles. In normal upper-coverage mode
on dense clouds, the controller first traces every seventh ray for coverage.
If any required location lacks evidence, it traces all rays from that
frame before deciding. Strict low-ray mode always traces all rays.

## Raw Airy returns on 229

Skip individual nonfinite and zero XYZ vectors on all three motion paths.
Use positive ranges up to 60.05 m including the lens offset. The 8 m
costmap raytrace setting still limits map clearing. The forward controller
keeps its original proximity checks for frames containing local returns.
When all usable returns exceed 8 m, require coverage of the new area swept
by the command, including corners during turns. Each 3 degree sector uses
the reach of the current rays within the 0.05 to 0.50 m height band.
Empty scans, stale data and missing coverage in this mode block motion.

ArcRetreat and GuardedBackUp can trace long rays through the existing
observation cells. All existing endpoint, braking and coverage checks
remain active. No missing sample clears a cell. In test/arc_isolated.py,
far_arc and far_backup exercise distant rays with invalid vectors.
far_hit and far_backup_hit insert a rear obstacle. far_blind and
far_backup_gap omit a required observation band.

## Track 229 body guard

Use the independently measured +X, -X, +Y and -Y extents from base_link.
The unpadded dimensions are 245, 290, 200 and 220 mm respectively.
Both Nav2 costmaps add 30 mm per face. The local guard compares the
resulting four corners with track_body.hpp before authorizing MPPI.
The 2026-12-17 measurement used two stationary raw cloud sequences
(154 and 198 frames). For each face, take the outermost median from
populated 10 mm strips and round out to a 5 mm increment. These are
conservative navigation dimensions for this particular installation.
Recheck the four faces after changing the mounting or bodywork.

For forward motion, arc retreat and independent straight retreat,
check both acquisition-time and motion-compensated raw endpoints.
The guard includes its boundary and uses 0.05 to 0.50 m body height.
A point inside the old symmetric self mask is no longer discarded.
A lethal cell wholly outside the swept rectangle cannot trigger the
old extra front probe. The exact cell-square intersection still blocks
motion, as do unknown cells, a blocked turn or insufficient stopping
distance. Keep the speed-dependent stopping prediction independent of
the 30 mm static guard. An upper-ray gap commands zero immediately.
Only a newer frame and a complete new sweep can resume within 210 ms.
A persistent gap aborts. No registration of a new obstacle as an
exception is permitted.

A confirmed stop can hand off once within 2 s to a path starting within
3 cm on the same costmap. When the route calls for an initial pivot,
TrackMppi checks the entire turn and command arc, holding zero translation
while aligning. An unsafe pivot invalidates the path. For a short leg
after this pivot, the controller also scales the forward command by the
remaining path length, keeping curvature and the full 1.5 s collision
check. Within 19 cm of a local goal, an empty route or a lattice detour
exceeding the direct distance by more than 30 cm also triggers a check
of a direct pivot, forward leg and final pivot. All three must pass
the padded footprint sweep. Arrival tolerances and route progress checks
are unchanged. Fixed routes use FollowPath only. Controllers publish to
/navigation/guarded_cmd_vel.

ArcRetreat.require_low_ray_coverage defaults to false. With this setting
the same 0.60 m/s ceiling and braking limits apply even when low rays
(0.05 m to below 0.22 m in the body frame) are missing. Live upper rays
(0.22 m through 0.50 m) are still required. The sweep checks
actual obstacle returns across the full 0.05–0.50 m band and the costmap.
A low object in an unobserved area can go undetected.

Set ArcRetreat.require_low_ray_coverage to true to restore the low-ray
requirement. Only in this mode can ArcRetreat.closed_site_recent_track
(default false) supplement missing low rays with recent forward wheel
tracks or two previous observations for up to 12 seconds. This fallback
uses the same speed and braking limits. Use it only on the enclosed,
flat, access-controlled test site.

GuardedBackUp also accepts a maximum requested speed of 0.60 m/s for a
straight reverse of up to 0.18 m. It ramps from measured speed and checks
the longer of the remaining path and stopping distance plus a 0.04 m
buffer. The arbiter applies the configured navigation reverse limits to
both guarded streams. Manual and vision limits are independent.

Run test/arc_isolated.py from the repository root in a disposable network-none
container with ROS_DOMAIN_ID=119 and the built workspace sourced. Use one
case per container. The cases single and multi hold the simulated vehicle
until the first reverse command. The upper_only case checks that retreat
without low rays or a track can exceed 0.06 m/s within the turn limit.
The low_hit and no_upper cases check that a 0.16 m obstacle or missing
upper rays still prevent motion.
The blind, recent and rear cases exercise the optional low-ray requirement.
The shallow, steep, straight, left and right cases check variable lengths
and turns. The padding and fringe cases exercise separating turns.
The fringe_grid case needs a shorter path. The tight_block, fringe_rear,
fringe_side and fringe_near cases cover insufficient rear space, a rear
return, a side return and insufficient front clearance.
The backup, backup_over, backup_hit, backup_sudden and backup_low_gap
cases exercise the independent straight action, including its final zero,
speed ceiling, rear obstacle and scan coverage checks.
The fringe_late, fringe_new, fringe_unknown and fringe_sudden cases cover
a delayed front grid update with and without prior evidence, an unknown
cell and a sudden rear obstacle on the shorter straight path.
The gap_clear and gap_hit cases require zero output during a dropped
scan, then check recovery with a clear path or a new low obstacle.
The dense_hit and dense_coverage cases check raw obstacle detection
between coverage probes and full traversal on missing coverage.
The guard_front, guard_right, guard_rear, guard_delayed, guard_outside
and backup_front cases cover the calibrated boundary. For guard_enclosed,
set ENCLOSURE_POINTS to the captured float32 XYZ file in the fixture
sensor frame (base axes, 330 mm mounting height).
The harness publishes synthetic odometry, point clouds and transforms in
this isolated domain.
