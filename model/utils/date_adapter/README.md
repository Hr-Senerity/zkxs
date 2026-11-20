# date_adapter

The package provides Airy IMU correction, Box filtering, Voxel filtering and lidar deskew. All three nodes use the installed [date_adapter.yaml](config/date_adapter.yaml). ROS 2 selects the matching node section and flattens nested keys under `ros__parameters` into dotted parameters, such as `voxel_filter.leaf_size_m`.

| ROS node name | Executable | Parameter groups |
| --- | --- | --- |
| `airy_imu_adapter` | `airy_imu_adapter_node` or `airy_imu_adapter_buffered` | `topics`, `frames`, `calibration`, `timestamp_checks` |
| `nav_cloud_deskew` | `nav_cloud_deskew` | `topics`, `frames`, `motion`, `timestamp_checks`, `compatibility` |
| `pointcloud_filter` | `pointcloud_filter_node` | `topics`, `box_filter`, `voxel_filter` |

### Launch

```bash
ros2 launch date_adapter date_adapter.launch.py
ros2 launch date_adapter date_adapter.launch.py enable_box_filter:=true enable_voxel_filter:=true enable_deskew:=true
```

| Argument | Default | Effect |
| --- | --- | --- |
| `enable_imu` | `true` | Starts one `airy_imu_adapter_buffered`, which transforms the measurement covariance along with the readings. Set it to `false` if another process already supplies the corrected IMU topic. |
| `start_pointcloud_filter` | `true` | Starts the shared filter node, including when both passes are off. |
| `enable_box_filter` | `false` | Sets the Box pass startup value on the shared filter node. |
| `enable_voxel_filter` | `false` | Sets the Voxel pass startup value on the shared filter node. |
| `enable_deskew` | `false` | Starts the independent `nav_cloud_deskew` node. |
| `params_file` | installed `config/date_adapter.yaml` | Sets the node configuration. The launch arguments supply the two filter enable flags when the filter starts. |

The package launch is standalone and can be included by a parent launch. When Box and Voxel are both enabled, one node runs Box first and Voxel second. If deskew is also enabled, the filter and deskew subscribe to the raw cloud in parallel. Deskew uses the original point timestamps and scan span, which can change if filtering removes samples at the scan boundaries. Its output has its own topic for consumers that choose to subscribe.

```text
/rslidar_imu_data -> airy_imu_adapter -> /rslidar_imu_data_corrected
/rslidar_points   -> pointcloud_filter -> /rslidar_points_filtered
                  -> nav_cloud_deskew -> /navigation/deskewed_points
                                      -> /navigation/deskew_status
```

### Airy IMU

`topics.input_imu` defaults to `/rslidar_imu_data` and `topics.output_imu` to `/rslidar_imu_data_corrected`, both `sensor_msgs/msg/Imu`. Use one executable for a given output topic. The buffered executable also accepts `topics.legacy_output_imu` for an optional second output.

`frames.output_imu` defaults to `rslidar`. The defaults are identity XYZW rotation, acceleration scale `1.0`, and zero XYZ gyro bias in rad/s. `calibration.enabled` defaults to `true`. With correction disabled, the node keeps publishing on the same topic and forwards the original stamp, frame, orientation, measurements and covariance. The startup option `timestamp_checks.drop_non_increasing` is off by default and applies in both modes when enabled. With correction active, the buffered executable transforms measurement covariance. The plain executable retains its historical covariance behavior. [The historical OmniFleet 104 calibration](config/reference/omnifleet_104_airy_imu.yaml) is installed as a separate reference file. The default launch loads only `config/date_adapter.yaml`. Confirm calibration on this vehicle before applying it.

### Lidar deskew

`topics.input_cloud` defaults to `/rslidar_points`. The cloud requires scalar FLOAT32/FLOAT64 fields named `x`, `y`, `z` and `timestamp`. Point timestamps are in seconds and must already use the same clock as the motion input. `topics.output_cloud` defaults to `/navigation/deskewed_points`. Output is XYZ-only FLOAT32 in `frames.map` (`map` by default), stamped at the scan midpoint. `topics.output_status` defaults to `/navigation/deskew_status` (`std_msgs/msg/String`).

With `motion.source: imu` (default), the node reads existing TF from `frames.base` (`base_link`) to `frames.lidar` (`rslidar`) and uses gyroscope samples from `topics.input_imu` (`/rslidar_imu_data_corrected`) and odometry from `topics.input_odometry` (`/lidar_odometry/pose`). With `motion.source: tf`, it uses existing map-to-lidar transforms at the scan endpoints and uses `motion.tf_wait_timeout_sec` (default `0.30` s). The node only listens to TF.

`timestamp_checks.max_scan_duration_sec` defaults to `0.20` s, `max_cloud_age_sec` to `0.50` s (`0.0` disables the age check), and `drop_non_increasing` to `true`. For the legacy prefixed defaults, set `compatibility.robot_id` or `OMNIFLEET_ROBOT_ID` and omit explicit topics and frames from the overrides. The supplied local YAML explicitly sets unprefixed topic and frame names and an empty robot ID.

### Box and Voxel

`topics.input_cloud` defaults to `/rslidar_points` and `topics.output_cloud` to `/rslidar_points_filtered`, both `sensor_msgs/msg/PointCloud2`. Both filters default to off. Set `box_filter.enabled` and `voxel_filter.enabled` independently. When both are enabled, Box runs first. Box uses inclusive bounds in the input frame, with meter-suffixed `min_x_m` through `max_z_m` keys and `keep_inside` (default) or `exclude_inside` mode. Voxel uses a positive leaf size in meters (default `0.10`) and retains the first point in each voxel in source row order.

The filter handles organized and unorganized clouds including row padding. XYZ must be scalar FLOAT32 or FLOAT64. With either filter enabled it removes non-finite XYZ, emits a packed unorganized cloud, and copies each surviving point record verbatim, including ring, intensity, time and per-record padding. It preserves the header, field layout, byte order and density flag. With both off, the node forwards the full message without parsing points. With either pass on, the node compacts its owned data buffer in place. Malformed clouds encountered while filtering are dropped with a throttled warning.

Use the raw cloud to filter in sensor coordinates and preserve raw fields. To filter deskewed XYZ in map coordinates, set `topics.input_cloud` to `/navigation/deskewed_points`.

```bash
ros2 run date_adapter pointcloud_filter_node --ros-args --params-file \
  "$(ros2 pkg prefix --share date_adapter)/config/date_adapter.yaml" \
  -p box_filter.enabled:=true -p voxel_filter.enabled:=true
```

### Runtime parameters

The next sample or frame processed after a successful update uses the full new configuration.

| Node | Writable parameters |
| --- | --- |
| `/airy_imu_adapter` | `calibration.enabled`, `calibration.rotation_xyzw`, `calibration.linear_acceleration_scale`, `calibration.angular_velocity_bias_rad_s` |
| `/pointcloud_filter` | `box_filter.enabled`, `box_filter.mode`, `box_filter.min_x_m`, `box_filter.max_x_m`, `box_filter.min_y_m`, `box_filter.max_y_m`, `box_filter.min_z_m`, `box_filter.max_z_m`, `voxel_filter.enabled`, `voxel_filter.leaf_size_m` |

```bash
ros2 param set /airy_imu_adapter calibration.enabled false
ros2 param set /pointcloud_filter voxel_filter.leaf_size_m 0.15
ros2 param set /pointcloud_filter voxel_filter.enabled true
```

Use a node's standard `set_parameters_atomically` service for updates that must take effect together, such as moving both bounds of an axis. The node validates the resulting configuration and rejects the entire batch if any value is invalid. Topics, IMU output frame and IMU timestamp checking are startup settings. Runtime changes last for the current process. Set YAML values for future launches, or use the launch arguments for the two filter flags.

The nodes move the received message into the publisher. The buffered IMU makes a separate copy only when its optional legacy output is configured. This avoids extra message copies inside the nodes. Cross-process transport still follows the configured ROS middleware.

### TODO

- **Time synchronization.** Confirm a common time base for Airy per-point timestamps and IMU samples, and measure the clock offset before deciding how to correct it.
- **Deskew comparison.** Compare the current pipeline with scan-internal backward motion compensation using per-point timestamps. Apply deskew at only one stage when integrating with MOLA. [FAST-LIVO2 reference implementation](https://github.com/hku-mars/FAST-LIVO2/blob/main/src/IMU_Processing.cpp)

### Migrating parameter files

The three former per-node YAML files are now combined in `config/date_adapter.yaml`. Update paths in custom launch commands. Grouped keys and their defaults are unchanged. For older flat-key configurations, use the following mapping when updating custom YAML and `-p` arguments.

| Previous keys | Grouped keys |
| --- | --- |
| IMU `input_topic`, `output_topic`, `legacy_output_topic`, `output_frame` | `topics.input_imu`, `topics.output_imu`, `topics.legacy_output_imu`, `frames.output_imu` |
| IMU `rotation_xyzw`, `linear_acceleration_scale`, `angular_velocity_bias` | `calibration.rotation_xyzw`, `calibration.linear_acceleration_scale`, `calibration.angular_velocity_bias_rad_s` |
| Deskew `input_cloud_topic`, `imu_topic`, `odom_topic`, `output_cloud_topic`, `status_topic` | `topics.input_cloud`, `topics.input_imu`, `topics.input_odometry`, `topics.output_cloud`, `topics.output_status` |
| Deskew `map_frame`, `base_frame`, `sensor_frame`, `robot_id` | `frames.map`, `frames.base`, `frames.lidar`, `compatibility.robot_id` |
| Deskew `motion_source`, `tf_wait_timeout_sec`, `max_scan_duration_sec`, `max_cloud_age_sec` | `motion.source`, `motion.tf_wait_timeout_sec`, `timestamp_checks.max_scan_duration_sec`, `timestamp_checks.max_cloud_age_sec` |
| IMU and deskew `drop_non_increasing_timestamps` | `timestamp_checks.drop_non_increasing` |
| Filter `input_topic`, `output_topic`, `box.*`, `voxel.*` | `topics.input_cloud`, `topics.output_cloud`, `box_filter.*` (bounds gain `_m`), `voxel_filter.*` |
