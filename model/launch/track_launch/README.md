# track_launch

Set `ZKXS_VEHICLE_TYPE=track` in [docker/zkxs.env](../../../docker/zkxs.env).
Run `scripts/deploy.sh --check` before deployment. The host requires `python3-yaml`.
After deployment `scripts/start.sh` starts both roles. Each container sources
its own install and runs only its own entry, `robot_core/robot_core.launch.py`
or `vision/vision.launch.py`. Without a configured identity Core waits in standby.
Otherwise it supervises the gateway, Task and velocity arbiter. Optional
`robot_core/config/function/{gateway,task_executor,velocity_arbiter}.yaml`
files override package defaults before deployment identity, path and binding settings.

## Nav2 settings

Core builds create `robot_core/config/function/nav2.yaml` from
[`nav2.default.yaml`](robot_core/config/function/nav2.default.yaml) when absent.
Keep one checkout per vehicle. Back up any local changes to the old tracked
`nav2.yaml` before upgrading. New builds preserve existing values and add missing
keys. Git ignores the runtime file. The deployment check never creates it.

Edit the runtime file for both the manual and Task launch entries. Restart Nav2
to load manual edits. For the goal/progress and critic groups, OmniFleet can
also apply the file values live while stopped with no navigation goal.
Online changes are read back from the controller and saved to the same file.
With the business stopped, the gateway saves first and confirms on startup.
Resetting a field or group copies its factory values. Direct ROS parameter
service calls alone change only the live node.

## Launch ownership

Run the supported launch entries in the deployed role container. Each logical
instance is exclusive within that container for a vehicle and ROS domain.
The manual and Task entries for MOLA, Grid and Nav2 take the same nonblocking
lock before starting children, including during DDS discovery. A conflicting
launch exits without stopping or adopting the existing instance. Stop the
original launcher and wait for its children before retrying. After a killed
business launcher, a surviving child is identified by PID and start time
for the deployment user. Do not delete lock files to recover.

Direct executable invocations and other containers with independent /tmp
are outside this launch guard. Use the normal role user and rebuild both
roles after upgrading the launch helper.

## Core devices

[Startup policy](robot_core/config/startup.yaml) accepts `auto`, `manual`, or
`disabled` per device. Only the sensor kit starts automatically by default.
Edit [device settings](robot_core/config/devices) for the serial port, camera
serial number and Airy receiver. Leave the independent body stop status unknown
until verified. The optional host Ethernet interface selects the port for
`host_network.ipv4_cidr`. Leaving it blank preserves existing host networking.
The SDK accepts a wildcard or the matching host address without a prefix.

For manual operation enter the existing Core container with its normal user.
Choose one device per terminal. Auto uses these same entries. Disabled entries
reject manual launch. Stop with Ctrl+C and wait for child cleanup before retrying.

```bash
source /opt/ros/jazzy/setup.bash
source /workspace/zkxs/install/robot_core/setup.bash
ros2 launch track_launch lidar.launch.py
ros2 launch track_launch track_drive.launch.py
ros2 launch track_launch orbbec.launch.py
ros2 launch track_launch sensor_kit.launch.py
```

Project driver debug entries `rslidar_sdk lidar_drive.launch.py config_path:=...`,
`track_sdk track_sdk.launch.py config:=...` and `orbbec_drive orbbec_drive.launch.py config:=...`
take the same per-vehicle device locks inside that container. Do not open devices
independently with vendor tools. For recorded input stop the hardware chain and
use `ros2 launch track_launch date_adapter.launch.py` with external points and IMU.
Keep replay isolated from live raw publishers.

## Business functions

The navigation entry uses Nav2 packages, including `nav2_common`, from the core overlay. It consumes a `nav_msgs/msg/OccupancyGrid` from `map_topic` (default `/map`). Choose one publisher for that topic. Use `mola_grid.launch.py` with the default empty `map_file`, or choose the optional Nav2 map server with `map_file:=/absolute/path/to/map.yaml` inside the core container. Supply `map → odom → base_link`, sensor transforms and `/odom`. The local costmap consumes `/lidar_odometry/deskewed_scan_points` and uses `rslidar` as the clearing ray origin. The default `GridBased` planner is CostAwareSmac2D. Pass `planner:=smac_2d` to use the official SmacPlanner2D under the same ID. [Cost-checked smoothing](../../planning/zkxs_cost_aware_smac/README.md)

DWB publishes velocity commands on `/navigation/cmd_vel`. The official PoseProgressChecker counts translation over 0.10 m or heading change over 0.5 rad as progress within the 25 s window. Its timer is independent of the task executor's three-second emergency-stop window. The sample footprint and speed limits require hardware validation.

Vision stays resident. Its [vehicle whitelist](vision/config/capabilities.yaml)
limits positive int32 IDs. An empty list permits none. Algorithm parameters
belong in [zkxs_vision_control/config](../../vision/zkxs_vision_control/config).
Use Task to request activation.

The standalone grid entry uses the deskewed MOLA cloud and publishes `/map`. [Grid setup and map version interfaces](../../localization/zkxs_mola_grid/README.md)

## LiDAR supervision

The vehicle entry starts the filter before the driver, plus one separate IMU adapter.
The driver and filter run in one process with isolated executors. If it exits unexpectedly, launch starts a fresh container and loads both components again. It can retry twice, with a two-second delay each time. The IMU adapter keeps running during the retries. The replacement managers are named `/lidar_pipeline_retry_1` and `/lidar_pipeline_retry_2`. The independent LiDAR launch stops its own processes and reports NOT_READY on the Core diagnostic topic if the retry budget is exhausted or if a container starts but fails to load both components within 20 seconds. Core keeps the gateway, task executor and velocity arbiter running. The launch uses /rslidar_points for the driver output and filter input. GuardedBackUp subscribes to the original scan only during a retreat and waits up to one second for discovery while stopped. Missing, stale or obstructed rear observations block motion. During a retreat, publishing to the external subscriber adds DDS serialization and transport. During cruise that subscription is released. Use a single LiDAR configuration with `send_packet_ros: false`. For ROS packet publishing, use the standalone SDK entry. Use `/rslidar_points_filtered` for RViz and recording. An external raw subscription triggers a driver warning and may require an extra copy and DDS publication.

The IMU adapter has its own two retries two seconds apart. Exhaustion stops
the vehicle LiDAR chain. After resolving the fault restart the device entry.
Core publishes `zkxs/lidar_pipeline` on `/diagnostics` twice per second.
The local supervisor monitors lightweight pulses remapped per launch session,
with no raw cloud reader. `health.lidar_detail` distinguishes `WAITING_MANUAL`,
`DISABLED` and `STOPPED` while `health.lidar` remains `UNKNOWN`.
After startup, a missing pulse for one second or a source stamp that has not
advanced past its positive high-water mark for one second gives `STALE`.
A stream with only zero stamps is stale. Restart the adapter when intentionally
rewinding source time. This test checks progression, not absolute timestamp age.
With fresh streams, three consecutive empty filter outputs give `EMPTY`.
One or two empty outputs are tolerated after valid data. Before the first
valid output the adapter can report `STARTING`. A nonempty frame with a
newer stamp and a healthy IMU restore `READY`. Heartbeats do not certify
point quality or downstream delivery. Supervisor exit or exhausted adapter retries
take priority and give `NOT_READY`.
These diagnostics do not authorize motion or replace the navigation freshness checks.

The Box controls are runtime settings. A new filter instance loads the configured YAML.
After a restart, clients should refresh `GET /parameters?group=box` and use the current
effective values and revision before submitting a new change.

The `robot_core` gateway launch defaults to `/rslidar_points_filtered` for preview with any DDS profile. Set `ZKXS_POINTCLOUD_PREVIEW_TOPIC` in the deployment environment if the filter output topic is customized. A legacy deployment that intentionally previews unfiltered clouds can set it to `/rslidar_points`. The independent `zkxs_vehicle_gateway` launch uses the gateway's original topic.
Use a literal ROS topic name for the override. Deployment preflight blocks
malformed names. A direct Core launch logs a warning and uses
`/rslidar_points_filtered` when the override is malformed. A valid topic
still needs a publisher.

Jetson deployment uses Fast DDS shared memory between compatible local processes and UDPv4 for discovery and remote peers. The core and vision containers share host IPC and `/dev/shm`. Set `ZKXS_DDS_MODE=udp` in `docker/zkxs.env`, deploy, and start the services to use UDPv4 only. The Airy hardware input remains UDP.

MOLA runs as a separate process and subscribes to filtered clouds with history depth 2 from `mola.yaml`. Its launch preloads the installed Fast DDS library before BridgeROS2 initializes. If the configured Fast DDS package or library is missing, launch reports the dependency and stops.

The core configs are under `robot_core/config/function`. Start the Airy pipeline and sensor TF before launching MOLA. The adapter uses a 0.08 m voxel filter and keeps each retained point's original fields. Box filtering and adapter-side deskew are disabled. MOLA is configured for `/rslidar_points_filtered`, `/rslidar_imu_data_corrected` and wheel odometry on `/odom`. When activated, MOLA uses linear deskew and publishes the deskewed scan for the grid and Nav2. The GICP point targets are 3,000 for matching and 10,000 for insertion into the local map. MOLA starts inactive. Source the locked MOLA build overlay before launching it. [MOLA build and TF wiring](../../localization/README.md)

For batch weight changes, call the controller node's standard `set_parameters_atomically` service with keys such as `FollowPath.PathDist.scale` and `FollowPath.GoalDist.scale`. All changed weights take effect at the next scoring cycle. Scales must be finite nonnegative doubles.

## Orbbec camera

Set devices.orbbec.startup to auto for startup or manual for individual testing.
Choose serial_number in robot_core/config/devices/orbbec.yaml. The default empty
string allows single-camera discovery. The wrapper keeps the V4L2 backend and
/camera/camera node, with two retries two seconds apart.
