# track_launch

The two container entry points, `robot_core/robot_core.launch.py` and `vision/vision.launch.py`, stay in standby and respond to SIGINT. Both wait without starting drivers, navigation or inference. Run `ros2 launch track_launch track.launch.py` for both standby entries, or use `start_robot_core:=false` or `start_vision:=false` to select one.

For manual testing, open a shell in the existing core container and source `/workspace/zkxs/install/robot_core/setup.bash`. Run one camera entry for the device. The project entry uses the existing V4L2 settings and retry behavior. Append `orbbec_serial:=<USB-serial>` to select a specific camera. The official Gemini entry accepts `uvc_backend:=v4l2`.

```bash
ros2 launch track_launch orbbec.launch.py
ros2 launch orbbec_camera gemini345_lg.launch.py uvc_backend:=v4l2
ros2 launch track_launch sensor_kit.launch.py
ros2 launch track_launch mola_grid.launch.py
ros2 launch track_launch navigation.launch.py map_topic:=/map
```

The navigation entry consumes a `nav_msgs/msg/OccupancyGrid` from `map_topic` (default `/map`). Pass `map_file:=/absolute/path/to/map.yaml` to start the optional map server using a YAML file inside the core container. Supply `map → odom → base_link`, sensor transforms and `/odom`. The local costmap consumes `/rslidar_points`. The default `GridBased` planner is CostAwareSmac2D. Pass `planner:=smac_2d` to use the official SmacPlanner2D under the same ID. [Cost-checked smoothing](../../planning/zkxs_cost_aware_smac/README.md)

DWB publishes velocity commands on `/navigation/cmd_vel`. The official PoseProgressChecker counts translation over 0.25 m or heading change over 0.5 rad as progress within the 10 s window. The sample footprint and speed limits require hardware validation.

The standalone vision entry is `ros2 launch track_launch inference.launch.py` after sourcing `/workspace/zkxs/install/vision/setup.bash` in the vision container. It waits for shutdown until an inference node is configured.

The standalone grid entry uses the deskewed MOLA cloud and publishes `/map`. [Grid setup and map version interfaces](../../localization/zkxs_mola_grid/README.md)

For batch weight changes, call the controller node's standard `set_parameters_atomically` service with keys such as `FollowPath.PathDist.scale` and `FollowPath.GoalDist.scale`. All changed weights take effect at the next scoring cycle. Scales must be finite nonnegative doubles.
