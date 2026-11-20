# date_adapter

C++ nodes for the RoboSense Airy IMU, lidar deskew and generic ROS 2 point cloud filtering. The YAML files in `config/` install under `share/date_adapter/config`.

| File | Exact ROS node name | Executable | Parameter groups |
| --- | --- | --- | --- |
| `airy_imu_adapter.yaml` | `airy_imu_adapter` | `airy_imu_adapter_node` or `airy_imu_adapter_buffered` | `topics`, `frames`, `calibration`, `timestamp_checks` |
| `nav_cloud_deskew.yaml` | `nav_cloud_deskew` | `nav_cloud_deskew` | `topics`, `frames`, `motion`, `timestamp_checks`, `compatibility` |
| `pointcloud_filter.yaml` | `pointcloud_filter` | `pointcloud_filter_node` | `topics`, `box_filter`, `voxel_filter` |

ROS 2 loads the section matching the node name. Nested keys under `ros__parameters` flatten to dotted parameters. For example, `voxel_filter` â†’ `leaf_size_m` is `voxel_filter.leaf_size_m` in the CLI.

### Airy IMU

`topics.input_imu` defaults to `/rslidar_imu_data` and `topics.output_imu` to `/rslidar_imu_data_corrected`, both `sensor_msgs/msg/Imu`. Use one executable for a given output topic. The buffered executable also accepts `topics.legacy_output_imu` for an optional second output.

`frames.output_imu` defaults to `rslidar`. The defaults are identity XYZW rotation, acceleration scale `1.0`, and zero XYZ gyro bias in rad/s. The input timestamp is preserved, with `timestamp_checks.drop_non_increasing` off by default. [The historical OmniFleet 104 calibration](config/reference/omnifleet_104_airy_imu.yaml) is supplied as a reference. Confirm calibration on this vehicle before applying it.

### Lidar deskew

`topics.input_cloud` defaults to `/rslidar_points`. The cloud requires scalar FLOAT32/FLOAT64 fields named `x`, `y`, `z` and `timestamp`. Point timestamps are in seconds and must already use the same clock as the motion input. `topics.output_cloud` defaults to `/navigation/deskewed_points`. Output is XYZ-only FLOAT32 in `frames.map` (`map` by default), stamped at the scan midpoint. `topics.output_status` defaults to `/navigation/deskew_status` (`std_msgs/msg/String`).

With `motion.source: imu` (default), the node reads existing TF from `frames.base` (`base_link`) to `frames.lidar` (`rslidar`) and uses gyroscope samples from `topics.input_imu` (`/rslidar_imu_data_corrected`) and odometry from `topics.input_odometry` (`/lidar_odometry/pose`). With `motion.source: tf`, it uses existing map-to-lidar transforms at the scan endpoints and uses `motion.tf_wait_timeout_sec` (default `0.30` s). The node only listens to TF.

`timestamp_checks.max_scan_duration_sec` defaults to `0.20` s, `max_cloud_age_sec` to `0.50` s (`0.0` disables the age check), and `drop_non_increasing` to `true`. For the legacy prefixed defaults, set `compatibility.robot_id` or `OMNIFLEET_ROBOT_ID` and omit explicit topics and frames from the overrides. The supplied local YAML explicitly sets unprefixed topic and frame names and an empty robot ID.

### Box and Voxel

`topics.input_cloud` defaults to `/rslidar_points` and `topics.output_cloud` to `/rslidar_points_filtered`, both `sensor_msgs/msg/PointCloud2`. Both filters default to off. Set `box_filter.enabled` and `voxel_filter.enabled` independently. When both are enabled, Box runs first. Box uses inclusive bounds in the input frame, with meter-suffixed `min_x_m` through `max_z_m` keys and `keep_inside` (default) or `exclude_inside` mode. Voxel uses a positive leaf size in meters (default `0.10`) and retains the first point in each voxel in source row order.

The filter handles organized and unorganized clouds including row padding. XYZ must be scalar FLOAT32 or FLOAT64. With either filter enabled it removes non-finite XYZ, emits a packed unorganized cloud, and copies each surviving point record verbatim, including ring, intensity, time and per-record padding. It preserves the header, field layout, byte order and density flag. With both off, it passes through the full message. It rejects invalid startup parameters and drops malformed clouds with a throttled warning.

Use the raw cloud to filter in sensor coordinates and preserve raw fields. To filter deskewed XYZ in map coordinates, set `topics.input_cloud` to `/navigation/deskewed_points`.

```bash
ros2 run date_adapter pointcloud_filter_node --ros-args --params-file \
  "$(ros2 pkg prefix --share date_adapter)/config/pointcloud_filter.yaml" \
  -p box_filter.enabled:=true -p voxel_filter.enabled:=true
```

### Migrating parameter files

Update custom YAML and `-p` arguments together with the executables. The grouping changes the parameter names while retaining the topic and frame values in the shipped defaults.

| Previous keys | Grouped keys |
| --- | --- |
| IMU `input_topic`, `output_topic`, `legacy_output_topic`, `output_frame` | `topics.input_imu`, `topics.output_imu`, `topics.legacy_output_imu`, `frames.output_imu` |
| IMU `rotation_xyzw`, `linear_acceleration_scale`, `angular_velocity_bias` | `calibration.rotation_xyzw`, `calibration.linear_acceleration_scale`, `calibration.angular_velocity_bias_rad_s` |
| Deskew `input_cloud_topic`, `imu_topic`, `odom_topic`, `output_cloud_topic`, `status_topic` | `topics.input_cloud`, `topics.input_imu`, `topics.input_odometry`, `topics.output_cloud`, `topics.output_status` |
| Deskew `map_frame`, `base_frame`, `sensor_frame`, `robot_id` | `frames.map`, `frames.base`, `frames.lidar`, `compatibility.robot_id` |
| Deskew `motion_source`, `tf_wait_timeout_sec`, `max_scan_duration_sec`, `max_cloud_age_sec` | `motion.source`, `motion.tf_wait_timeout_sec`, `timestamp_checks.max_scan_duration_sec`, `timestamp_checks.max_cloud_age_sec` |
| IMU and deskew `drop_non_increasing_timestamps` | `timestamp_checks.drop_non_increasing` |
| Filter `input_topic`, `output_topic`, `box.*`, `voxel.*` | `topics.input_cloud`, `topics.output_cloud`, `box_filter.*` (bounds gain `_m`), `voxel_filter.*` |
