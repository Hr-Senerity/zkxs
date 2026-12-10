# track_launch

Run `ros2 launch track_launch track.launch.py` for both container entries, or use `start_robot_core:=false` or `start_vision:=false` to select one. Robot Core stays in standby until a gateway identity is configured. A configured core starts Airy through `lidar.launch.py` with [robot_core/config/devices/airy.yaml](robot_core/config/devices/airy.yaml) by default.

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

The core configs are under `robot_core/config/function`. Start the Airy driver and sensor TF, then run the adapter and MOLA entries. The adapter uses a 0.08 m voxel filter and keeps each retained point's original fields. Box filtering and adapter-side deskew are disabled. MOLA is configured for `/rslidar_points_filtered`, `/rslidar_imu_data_corrected` and wheel odometry on `/odom`. When activated, MOLA uses linear deskew and publishes the deskewed scan for the grid and Nav2. The GICP point targets are 3,000 for matching and 10,000 for insertion into the local map. MOLA starts inactive. Source the locked MOLA build overlay before launching it. [MOLA build and TF wiring](../../localization/README.md)

For batch weight changes, call the controller node's standard `set_parameters_atomically` service with keys such as `FollowPath.PathDist.scale` and `FollowPath.GoalDist.scale`. All changed weights take effect at the next scoring cycle. Scales must be finite nonnegative doubles.
