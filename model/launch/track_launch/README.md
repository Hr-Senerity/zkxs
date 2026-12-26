# track_launch

Select the vehicle and equipment in [docker/aether.env](../../../docker/aether.env).
Default Track equipment (also used when model keys are absent):

```ini
AETHER_VEHICLE_TYPE=track
AETHER_LIDAR_MODEL=rs_airy
AETHER_IMU_MODEL=rs_airy
AETHER_CAMERA_MODEL=orbbec_gemini_345lg
AETHER_COMPUTE_MODEL=orin_nx
```

Keep `AETHER_VEHICLE_ID` unique per vehicle. The [registry](../aether_vehicle_selection/package.xml)
selects the package. Its [manifest](package.xml) binds the `track` profile in the
[hardware table](../../common/aether_device_launch/config/hardware.yaml).
The [Track Sensor Kit Xacro](../../vehicle/track_sensor_kit/urdf/track_sensor_kit.urdf.xacro)
is the single source of mounting transforms. The vehicle entry passes the selected
LiDAR and camera IDs to the Sensor Kit. It expands their independent mounts at
startup and keeps the board IMU fixed. Both sensors use the same translation.
MID-360S axes align with the body, while Airy uses a yaw of pi. The Sensor Kit launches
`robot_state_publisher` to publish these transforms on `/tf_static`.
An older Track environment can omit the four hardware keys. Explicit empty
or unknown values fail preflight. Select device start policies separately.
For both models set `AETHER_LIDAR_HOST_INTERFACE` to the dedicated Ethernet port.
For MID-360S set both LiDAR and IMU to `livox_mid360s`. Use a full deploy
after changing models. The same managed connection changes from 192.168.1.102/24
to 192.168.1.50/24 and back. A conflicting business subnet blocks MID-360S.
[Receiver configuration](robot_core/config/devices/mid360s.yaml) holds the host
IP, UDP ports and optional serial number. Never set the peer IP in the environment.
The existing buffered adapter takes SI measurements. Only Airy uses the DIFOP rotation. The chassis
IMU continues to publish. The same [resolver](../../../scripts/vehicle_config.py)
checks source and installed selections for both roles. The gateway reports the
selection in a read-only `hardware` object. Check diagnostics for actual data
and the SDK capability fields for motion modes.

Run `sudo bash scripts/deploy.sh --check` before deployment. The host requires `python3-yaml`.
After a successful check run `sudo bash scripts/deploy.sh` and then
`sudo bash scripts/start.sh` for a fresh installation. Use
`sudo bash scripts/start.sh --reload all` to refresh existing processes
after rebuilding. Each container sources
its own install and runs only its own entry, `robot_core/robot_core.launch.py`
or `vision/vision.launch.py`. Without a configured identity Core waits in standby.
Otherwise it supervises the gateway, Task and velocity arbiter.
[business.yaml](robot_core/config/function/business.yaml) overlays package defaults.
The gateway and Task inherit the shared settings. The arbiter uses its own section.
Deployment identity, paths and binding settings are applied last.

## Nav2 settings

Both manual and Task launches load the same version-controlled
[nav2.yaml](robot_core/config/function/nav2.yaml). Deploy configuration changes
with the vehicle software. P1 changes only the running controller. The gateway
verifies live values and stores receipts for reconciliation, never for launch.
A new controller loads the vehicle configuration. Disconnecting the App or
restarting the gateway alone leaves live controller values unchanged.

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
source /workspace/aether/install/robot_core/setup.bash
ros2 launch track_launch lidar.launch.py
ros2 launch track_launch track_drive.launch.py
ros2 launch track_launch orbbec.launch.py
# Only when sensor_kit was changed to manual
ros2 launch track_launch sensor_kit.launch.py
```

Project driver debug entries `rslidar_sdk lidar_drive.launch.py config_path:=...`,
`track_sdk track_sdk.launch.py config:=...` and `orbbec_drive orbbec_drive.launch.py config:=...`
take the same per-vehicle device locks inside that container. Do not open devices
independently with vendor tools. For recorded input stop the hardware chain and
use `ros2 launch track_launch date_adapter.launch.py` with external points and IMU.
Keep replay isolated from live raw publishers.

## Business functions

The navigation entry uses Nav2 packages, including `nav2_common`, from the core overlay. It consumes a `nav_msgs/msg/OccupancyGrid` from `map_topic` (default `/map`). Choose one publisher for that topic. Use `mola_grid.launch.py` with the default empty `map_file`, or choose the optional Nav2 map server with `map_file:=/absolute/path/to/map.yaml` inside the core container. Supply `map → odom → base_link`, sensor transforms and `/odom`. The local costmap consumes `/lidar/points_filtered`. The global costmap consumes `/lidar_odometry/deskewed_scan_points` and uses `lidar_link` as the clearing ray origin. The default `GridBased` planner is CostAwareSmacLattice. Pass `planner:=smac_2d` to use the official SmacPlanner2D under the same ID. [Cost-checked smoothing](../../planning/aether_cost_aware_smac/README.md)

ControllerServer sends TrackMppi and ArcRetreat samples on /navigation/internal/controller. Straight backup uses /navigation/internal/behavior. ControllerGuard publishes the single /navigation/cmd_vel stream inside controller_server. [MPPI configuration](../../planning/aether_mppi_planner/README.md) uses the vehicle nav2.yaml rectangle and padding for both costmaps and the motion guards. The progress checker counts translation over 0.10 m or rotation over 0.5 rad within 5 s. Validate the configuration on hardware.

Vision stays resident. The launch intersects the [vehicle whitelist](vision/config/capabilities.yaml)
with the compute profile's allowed IDs, implemented features and configured
inputs. Manual camera startup retains the configured eligibility. Disabling
the camera, color or the required mount transform removes both features.
A known-size AprilTag supports PnP without aligned depth. The default QR
side length is zero and requires registered depth. An empty whitelist
permits no features. Use positive int32 IDs. Algorithm parameters
belong in [aether_vision_control/config](../../vision/aether_vision_control/config).
Use Task to request activation.

The standalone grid entry uses the deskewed MOLA cloud and publishes `/map`. [Grid setup and map version interfaces](../../localization/aether_mola_grid/README.md)

## LiDAR supervision

The vehicle entry starts the filter before the driver, plus one separate IMU adapter.
The `date_adapter/lidar_pipeline` executable resolves the filter and the selected driver in the ament component index. It creates both plugins locally with intra-process communication and separate executors, without a component manager or DDS load services. Launch waits up to 20 seconds for the child to acknowledge both constructors. READY also requires current filter and IMU output pulses. If the process exits unexpectedly, launch retries twice at two-second intervals with a fresh filter pulse topic each time. The IMU adapter keeps running during retries. A load deadline or exhausted retry budget stops the independent LiDAR launch and reports NOT_READY. Core keeps the gateway, task executor and velocity arbiter running. The launch uses /lidar/points_raw for the driver output and filter input. GuardedBackUp subscribes to the original scan only during a retreat and waits up to one second for discovery while stopped. Missing, stale or obstructed rear observations block motion. During a retreat, publishing to the external subscriber adds DDS serialization and transport. During cruise that subscription is released. Use a single LiDAR configuration with `send_packet_ros: false`. For ROS packet publishing, use the standalone SDK entry. Use `/lidar/points_filtered` for RViz and recording. An external raw subscription triggers a driver warning and may require an extra copy and DDS publication.

The IMU adapter has its own two retries two seconds apart. Exhaustion stops
the vehicle LiDAR chain. After resolving the fault restart the device entry.
Core publishes `aether/lidar_pipeline` on `/diagnostics` twice per second.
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

The vehicle resolver selects `box_filter.models[AETHER_LIDAR_MODEL]` from
[date_adapter.yaml](robot_core/config/function/date_adapter.yaml). Limits use the
input `lidar_link` axes before the 5 cm voxel pass. The Airy X interval is
[-0.29, 0.31] m. The forward-facing MID-360S uses [-0.31, 0.29] m with the same
Y/Z limits. Verify this inferred MID-360S envelope against the physical mount.
The buffered IMU adapter labels corrected samples `lidar_link`; raw Airy IMU
retains `airy_imu`. The vehicle MOLA entry forces `MOLA_TF_FOOTPRINT_LINK`
empty, including for a custom config file. This suppresses only the optional
identity transform to `base_footprint`.

Online Box edits last only for the current filter instance.
After a restart, clients should refresh `GET /parameters?group=box` and use the current
effective values and revision before submitting a new change.

The `robot_core` gateway launch defaults to `/lidar/points_filtered` for preview with any DDS profile. Set `AETHER_POINTCLOUD_PREVIEW_TOPIC` in the deployment environment if the filter output topic is customized. A legacy deployment that intentionally previews unfiltered clouds can set it to `/lidar/points_raw`. The independent `aether_vehicle_gateway` launch uses the gateway's original topic.
Use a literal ROS topic name for the override. Deployment preflight blocks
malformed names. A direct Core launch logs a warning and uses
`/lidar/points_filtered` when the override is malformed. A valid topic
still needs a publisher.

Jetson deployment uses Fast DDS shared memory between compatible local processes and UDPv4 for discovery and remote peers. The core and vision containers share host IPC and `/dev/shm`. Set `AETHER_DDS_MODE=udp` in `docker/aether.env`, deploy, and start the services to use UDPv4 only. The Airy hardware input remains UDP.

MOLA runs as a separate process and subscribes to filtered clouds with history depth 2 from `mola.yaml`. Its launch preloads the installed Fast DDS library before BridgeROS2 initializes. If the configured Fast DDS package or library is missing, launch reports the dependency and stops.

The core configs are under `robot_core/config/function`. Start the selected LiDAR pipeline and sensor TF before launching MOLA. The adapter excludes the chassis in `lidar_link` using the box in `date_adapter.yaml`, then applies a 0.05 m voxel filter and keeps each retained point's original fields. Adapter-side deskew is disabled. MOLA is configured for `/lidar/points_filtered`, `/lidar/imu` and wheel odometry on `/odom`. MOLA starts inactive. Once active, it deskews the near returns separately and adds them to the published scan without a second chassis box. GICP uses the adaptive range filter and targets 3,000 points for matching and 10,000 for insertion into the local map. [MOLA build and TF wiring](../../localization/README.md)

The [2D grid](../../localization/aether_mola_grid/README.md) marks hits up to 20 m and clears observed rays up to 25 m. Nav2 obstacle layers keep their own ranges in `nav2.yaml`.

Track uses `aether_mppi_planner::TrackMppi` for `FollowPath`. Check its critics and weights in [Track nav2.yaml](robot_core/config/function/nav2.yaml). Online MPPI tuning is deferred (F20). The DWB scoring parameters apply only to [MINI HotDWB](../ranger_mini_launch/robot_core/config/function/nav2.yaml). MINI ships with CAN transmit and camera disabled.

## Orbbec camera

Set `devices.orbbec.startup` to `auto` for automatic startup or `manual` for individual testing.
Set `AETHER_CAMERA_MODEL=orbbec_gemini_336l` for Gemini 336L or retain
`orbbec_gemini_345lg` for the default 345Lg. The [vehicle entry](robot_core/launch/devices/orbbec.launch.py)
passes the selected model and [one configuration](robot_core/config/devices/orbbec.yaml)
to the driver. Run `ros2 launch track_launch orbbec.launch.py` inside Core
when the device is manual and no other instance owns it.

Both profiles use YUYV 1280×720 at 30 Hz and the Jetson NV12 pool. Y16 depth
at 30 Hz starts at 640×360 for 336L or 640×480 for 345Lg. Hardware D2C targets
the color grid. 336L requires a matching grid. Only the verified 345Lg grid
mismatch permits a corrective resample. Consumers use the resulting pixels
directly. For the 345Lg [MJPG fallback](../../drivers/orbbec_drive/README.md), turn off
the pool, use SW alignment with COLOR, full_frame and frame sync, and
redeploy both roles. Vision then defaults to raw. HEVC previews are unavailable.
The depth and LiDAR profiles have independent availability under the media
master switch.
Choose serial_number in robot_core/config/devices/orbbec.yaml. The default empty
string allows single-camera discovery. The wrapper keeps the V4L2 backend and
/camera/camera node, with two retries two seconds apart.
