# track_launch

The two container entry points are `robot_core/robot_core.launch.py` and `vision/vision.launch.py` in the installed package share. Run `ros2 launch track_launch track.launch.py` in a workspace containing both stacks, or use `start_robot_core:=false` or `start_vision:=false` to select a side.

Core keeps the existing Orbbec settings and retries. Vision stays in standby until an inference consumer is added. `enable_sensor_kit:=true` starts the existing static transform publisher.

Navigation is initially disabled. When explicitly enabled, provide the `nav_msgs/msg/OccupancyGrid` using `map_topic` (default `/map`), or use `map_file:=/absolute/path/to/map.yaml` to start the optional map server. Supply `map → odom → base_link`, sensor transforms, and `/odom`. The local costmap consumes `/rslidar_points`. Planner and controller output are SmacPlanner2D and DWB. The deployment environment can set `ZKXS_NAVIGATION_ENABLED`, `ZKXS_NAVIGATION_MAP_TOPIC`, `ZKXS_NAVIGATION_MAP_FILE`, and `ZKXS_SENSOR_KIT_ENABLED`. A configured map file path is inside the core container. Commands publish on `/navigation/cmd_vel` for future arbitration. The footprint and speed limits in the sample are commissioning values and require hardware validation.

For batch weight changes, call the controller node's standard `set_parameters_atomically` service with keys such as `FollowPath.PathDist.scale` and `FollowPath.GoalDist.scale`. All changed weights take effect at the next scoring cycle. Scales must be finite nonnegative doubles.
