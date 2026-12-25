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

Build nav2_mppi_controller and aether_mppi_planner in the robot_core image.
Run colcon test --packages-select aether_mppi_planner with BUILD_TESTING enabled.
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
The limits are 0.12 m/s in reverse, 0.16 rad/s of yaw and 5 s per action.
The controller checks fresh scans and wheel odometry, the padded sweep
including swinging corners, and the stopping arcs of measured and requested
motion. It commands zero until measured standstill at both ends. A rejected
sweep before motion permits replanning in place. Braking uses 0.30 m/s²
and a 0.50 s delay allowance. At 0.12 m/s this model reserves 0.084 m for braking.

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

## Raw LiDAR observations

Skip individual nonfinite and zero XYZ vectors on all three motion paths.
All LiDAR models use the same inclusive upper bound of 60.05 m. The 8 m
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

## Track body guard

Edit the local costmap footprint and padding in the vehicle nav2.yaml.
YAML aliases share both values with the global costmap, controller_server
and behavior_server. Track extends 0.270 m forward and rearward and
0.185 m to either side. Padding of 0.050 m applies once to each face.
All three motion guards use the same base_link rectangle. MPPI rejects
a mismatch with the live padded footprint. Verify after body changes.
Raw checks use /lidar/points_raw. The controller resume check and
local obstacle layer use /lidar/points_filtered.

For forward motion, arc retreat and independent straight retreat,
check both acquisition-time and motion-compensated raw endpoints.
The guard includes its boundary and uses 0.05 to 0.50 m body height.
A point inside the old symmetric self mask is no longer discarded.
A lethal cell wholly outside the swept rectangle cannot trigger the
old extra front probe. The exact cell-square intersection still blocks
motion, as do unknown cells, a blocked turn or insufficient stopping
distance. Keep the speed-dependent stopping prediction independent of
the configured static padding. An upper-ray gap commands zero immediately.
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
are unchanged. Fixed routes use FollowPath only. The Task executor keeps its existing lease policy and does not create entry or bypass paths. ControllerServer publishes to
/navigation/internal/controller. The isolated plugin tests observe this internal input.
ControllerGuard owns the only /navigation/cmd_vel publisher in controller_server.

Track requires both low (0.05 to below 0.22 m) and upper (0.22 to 0.50 m)
ray coverage. The production profile disables closed_site_recent_track.
A gap cannot be filled with old observations in this profile.

GuardedBackUp accepts up to 0.06 m/s on /navigation/internal/behavior for a
straight reverse of up to 0.18 m. The independent guarded controller channel
has a 0.12 m/s reverse ceiling. Both retain their braking and coverage checks.

Run test/arc_isolated.py from the repository root in a disposable network-none
container with ROS_DOMAIN_ID=119 and the built workspace sourced. Use one
case per container. The cases single and multi hold the simulated vehicle
until the first reverse command. The upper_only case checks refusal when low rays are missing.
The low_hit and no_upper cases check that a 0.16 m obstacle or missing
upper rays still prevent motion.
The blind, recent and rear cases explicitly exercise the optional recent-track fallback.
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
