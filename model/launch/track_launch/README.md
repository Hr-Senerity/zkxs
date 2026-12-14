# track_launch

Run `ros2 launch track_launch track.launch.py` for both container entries, or use `start_robot_core:=false` or `start_vision:=false` to select one. Robot Core stays in standby until a gateway identity is configured. A configured core starts the composed Airy pipeline with [robot_core/config/devices/airy.yaml](robot_core/config/devices/airy.yaml) by default.

For manual testing, open a shell in the existing core container and source `/workspace/zkxs/install/robot_core/setup.bash`. Run one camera entry for the device. The project entry uses the existing V4L2 settings and retry behavior. Append `orbbec_serial:=<USB-serial>` to select a specific camera. The official Gemini entry accepts `uvc_backend:=v4l2`.

```bash
ros2 launch track_launch orbbec.launch.py
ros2 launch orbbec_camera gemini345_lg.launch.py uvc_backend:=v4l2
ros2 launch track_launch sensor_kit.launch.py
ros2 launch track_launch lidar.launch.py
ros2 launch track_launch date_adapter.launch.py
ros2 launch track_launch mola.launch.py
ros2 launch track_launch mola_grid.launch.py
ros2 launch track_launch navigation.launch.py map_topic:=/map
```

The navigation entry uses Nav2 packages, including `nav2_common`, from the core overlay. It consumes a `nav_msgs/msg/OccupancyGrid` from `map_topic` (default `/map`). Choose one publisher for that topic. Use `mola_grid.launch.py` with the default empty `map_file`, or choose the optional Nav2 map server with `map_file:=/absolute/path/to/map.yaml` inside the core container. Supply `map → odom → base_link`, sensor transforms and `/odom`. The local costmap consumes `/lidar_odometry/deskewed_scan_points` and uses `rslidar` as the clearing ray origin. The default `GridBased` planner is CostAwareSmac2D. Pass `planner:=smac_2d` to use the official SmacPlanner2D under the same ID. [Cost-checked smoothing](../../planning/zkxs_cost_aware_smac/README.md)

DWB publishes velocity commands on `/navigation/cmd_vel`. The official PoseProgressChecker counts translation over 0.10 m or heading change over 0.5 rad as progress within the 25 s window. Its timer is independent of the task executor's three-second emergency-stop window. The sample footprint and speed limits require hardware validation.

The standalone vision entry is `ros2 launch track_launch inference.launch.py` after sourcing `/workspace/zkxs/install/vision/setup.bash` in the vision container. It waits for shutdown until an inference node is configured.

The standalone grid entry uses the deskewed MOLA cloud and publishes `/map`. [Grid setup and map version interfaces](../../localization/zkxs_mola_grid/README.md)

In the deployed core, setting `ZKXS_AIRY_CONFIG` to the vehicle YAML starts the composed driver and filter with a separate IMU adapter. An unset value uses the packaged Airy YAML in a direct Core launch. An explicitly empty value skips the Airy driver and starts the standalone point cloud filter and IMU adapter. In Compose, set `ZKXS_AIRY_CONFIG` to the desired in-container YAML path to enable it. For manual testing of the composed pipeline, start `ros2 launch track_launch lidar_pipeline.launch.py config_path:=/absolute/path/to/vehicle-airy.yaml`. The driver and filter run in one process with isolated executors. If it exits unexpectedly, launch starts a fresh container and loads both components again. It can retry twice, with a two-second delay each time. The IMU adapter keeps running during the retries. The replacement managers are named `/lidar_pipeline_retry_1` and `/lidar_pipeline_retry_2`. The independent LiDAR launch stops its own processes and reports NOT_READY on the Core diagnostic topic if the retry budget is exhausted or if a container starts but fails to load both components within 20 seconds. Core keeps the gateway, task executor and velocity arbiter running. The launch uses /rslidar_points for the driver output and filter input. GuardedBackUp subscribes to the original scan only during a retreat and waits up to one second for discovery while stopped. Missing, stale or obstructed rear observations block motion. During a retreat, publishing to the external subscriber adds DDS serialization and transport. During cruise that subscription is released. Use a single LiDAR configuration with `send_packet_ros: false`. For ROS packet publishing, use the standalone SDK entry. Use `/rslidar_points_filtered` for RViz and recording. An external raw subscription triggers a driver warning and may require an extra copy and DDS publication.

The standalone IMU adapter and, in external-input mode, the standalone filter
each have their own two retries per launch, two seconds apart. A retry uses the
same parameter file. The composed filter stays under the component container's
existing supervisor. If an adapter exhausts its retries, Core reports its name
in `health.lidar_detail` and keeps the other processes online. After resolving
the fault, restart Core to reset the failure and retry budget.

Core publishes `zkxs/lidar_pipeline` on `/diagnostics` twice per second.
The filter and IMU adapter report local output health on private
`~/output_pulse` topics at up to 5 Hz. Rebuild and restart date_adapter,
track_launch and the gateway together. These internal topics now use
`std_msgs/msg/String` in place of `std_msgs/msg/Empty`.
After startup, a missing pulse for one second or a source stamp that has not
advanced past its positive high-water mark for one second gives `STALE`.
A stream with only zero stamps is stale. Restart the adapter when intentionally
rewinding source time. This test checks progression, not absolute timestamp age.
With fresh streams, three consecutive empty filter outputs give `EMPTY`.
One or two empty outputs are tolerated after valid data. Before the first
valid output the adapter can report `STARTING`. A nonempty frame with a
newer stamp and a healthy IMU restore `READY`. Heartbeats do not certify
point quality or downstream delivery. Core keeps waiting for first external
input when Airy is disabled. Supervisor exit or exhausted adapter retries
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

Set `ZKXS_ORBBEC_ENABLED=true` to start the existing standalone driver when the hardware is installed. The core Orbbec YAML supplies the RGB and depth configuration. Set `ROBOT_ORBBEC_SERIAL` to select a specific connected camera.
