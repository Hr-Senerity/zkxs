# date_adapter

### Track vehicle pipeline

The [vehicle launch](../../launch/track_launch/robot_core/launch/devices/lidar.launch.py) starts `date_adapter/lidar_pipeline` with the point cloud filter and one selected driver in a shared process. It loads the plugins directly without a ROS `LoadNode` round trip. Keep the separate buffered IMU adapter running. Airy and MID-360S both provide SI samples. Only Airy uses the vehicle DIFOP rotation. The vehicle performs Box and voxel filtering here and deskews once in MOLA.

The launch and preflight use the same [selector](../../../scripts/vehicle_config.py).
The vehicle file keeps six limits per LiDAR under `box_filter.models`. The
selected bounds become the existing flat `box_filter.min_x_m` etc. on the
filter only. The static composition passes these overrides to the filter
factory, without publishing or copying a second cloud. Vehicle replay and
package launch with a vehicle `params_file` use the same installed vehicle
profile and LiDAR/IMU selection. A bare node given only the nested vehicle
file rejects unresolved bounds. Keep the flat sample below for isolated tests.

### Standalone tools

The package provides Airy IMU correction, Box filtering, Voxel filtering and lidar deskew. Both nodes use the installed [date_adapter.yaml](config/date_adapter.yaml). ROS 2 selects the matching node section and flattens nested keys under `ros__parameters` into dotted parameters, such as `voxel_filter.leaf_size_m`.

| ROS node name | Executable | Parameter groups |
| --- | --- | --- |
| `airy_imu_adapter` | `airy_imu_adapter_node` or `airy_imu_adapter_buffered` | `topics`, `frames`, `calibration`, `timestamp_checks` |
| `pointcloud_filter` | `pointcloud_filter_node` | `topics`, `deskew`, `box_filter`, `voxel_filter` |

### Launch

```bash
ros2 launch date_adapter date_adapter.launch.py
ros2 launch date_adapter date_adapter.launch.py enable_box_filter:=true enable_voxel_filter:=true enable_deskew:=true
```

| Argument | Default | Effect |
| --- | --- | --- |
| `enable_imu` | `true` | Starts one `airy_imu_adapter_buffered`, which transforms the measurement covariance along with the readings. Set it to `false` if another process already supplies the corrected IMU topic. |
| `start_pointcloud_filter` | `true` | Keeps the point cloud node running with deskew off, including when both filters are off. |
| `enable_box_filter` | `false` | Sets the Box pass startup value on the shared filter node. |
| `enable_voxel_filter` | `false` | Sets the Voxel pass startup value on the shared filter node. |
| `enable_deskew` | `false` | Enables the deskew stage and starts the same point cloud node even when `start_pointcloud_filter` is false. |
| `params_file` | installed `config/date_adapter.yaml` | Sets the node configuration. The launch arguments supply the two filter enable flags when the filter starts. |

The standalone launch can be included by a parent launch. The cloud launch switches set startup values for the stages below. With both `start_pointcloud_filter` and `enable_deskew` false the cloud node is skipped. There is one raw cloud subscription and one point cloud publisher.

```text
/lidar/imu_raw -> airy_imu_adapter -> /lidar/imu
/lidar/points_raw   -> pointcloud_filter [Deskew -> Box -> Voxel] -> /lidar/points_filtered
```

### LiDAR IMU (historical executable name: airy_imu_adapter)

`topics.input_imu` defaults to `/lidar/imu_raw` and `topics.output_imu` to `/lidar/imu`, both `sensor_msgs/msg/Imu`. Use one executable for a given output topic.

`frames.output_imu` defaults to `lidar_link`. The defaults are identity XYZW rotation, acceleration scale `1.0`, and zero XYZ gyro bias in rad/s. `calibration.enabled` defaults to `true`. With correction disabled, the node keeps publishing on the same topic and forwards the original stamp, frame, orientation, measurements and covariance. The startup option `timestamp_checks.drop_non_increasing` is off by default and applies in both modes when enabled. With correction active, the buffered executable transforms measurement covariance. The plain executable retains its historical covariance behavior. [The historical OmniFleet 104 calibration](config/reference/omnifleet_104_airy_imu.yaml) is installed as a separate reference file. The default launch loads only `config/date_adapter.yaml`. Confirm calibration on this vehicle before applying it.

### Lidar deskew

The first pipeline stage uses the raw cloud on `topics.input_cloud` (default `/lidar/points_raw`) and writes XYZ in the **lidar coordinate system at the scan midpoint**. This midpoint is also the output header stamp when deskew is enabled. The original `frame_id` and all other point fields are preserved for surviving points, including original per-point `timestamp` values. Input XYZ and `timestamp` must be scalar FLOAT32 or FLOAT64. The timestamps are absolute seconds in the motion input's clock. The stage drops invalid points and compacts organized input using its row layout, including padding. With deskew off, the pipeline retains the original header.

In `deskew.motion.source: imu` mode (default), the node listens to vehicle base-to-lidar TF and reads `deskew.topics.input_imu` (default `/lidar/imu`) and `deskew.topics.input_odometry` (default `/lidar_odometry/pose`). In `tf` mode it interpolates existing map-to-lidar TF at the scan endpoints, including the reference pose. The frame names are under `deskew.frames`. TF is receive-only.

Deskew uses a three-frame FIFO that drops the oldest on overflow, a 200 ms maximum scan duration, and a 500 ms cloud-age limit measured from the first point. Defaults and non-increasing timestamp checks are under `deskew.timestamp_checks`. Missing IMU/odometry/extrinsic coverage can wait up to `deskew.motion.imu_wait_timeout_sec` from receipt (default 0.50 s), subject to the age limit. Missing TF is capped by `deskew.motion.tf_wait_timeout_sec` (default 0.30 s), using both receipt time and midpoint age. `deskew.topics.output_status` (default `/navigation/deskew_status`) is a diagnostic string published only when deskew is enabled. Its processing time measures a successful processing attempt, including the final filters and publish.

The pipeline publishes the final cloud on `topics.output_cloud` (default `/lidar/points_filtered`). The former map-frame, XYZ-only `/navigation/deskewed_points` output is removed. Track sends `/lidar/points_filtered` to MOLA for deskew.

### Box and Voxel

`topics.input_cloud` defaults to `/lidar/points_raw` and `topics.output_cloud` to `/lidar/points_filtered`, both `sensor_msgs/msg/PointCloud2`. Both filters default to off. Set `box_filter.enabled` and `voxel_filter.enabled` independently. When both are enabled, Box runs first. Box uses inclusive bounds in the input frame, with meter-suffixed `min_x_m` through `max_z_m` keys and `keep_inside` (default) or `exclude_inside` mode. Voxel uses a positive leaf size in meters (default `0.10`) and retains the first point in each voxel in source row order.

The filter handles organized and unorganized clouds including row padding. XYZ must be scalar FLOAT32 or FLOAT64. With either filter enabled it removes non-finite XYZ, emits a packed unorganized cloud, and copies each surviving point record verbatim, including ring, intensity, time and per-record padding. It preserves the header, field layout, byte order and density flag. With both off, the node forwards the full message without parsing points. With either pass on, the node compacts its owned data buffer in place. Malformed clouds encountered while filtering are dropped with a throttled warning.

Box bounds are in the lidar frame at the scan midpoint when deskew is enabled. When deskew is off, Box uses the received cloud coordinates.

```bash
ros2 run date_adapter pointcloud_filter_node --ros-args --params-file \
  "$(ros2 pkg prefix --share date_adapter)/config/date_adapter.yaml" \
  -p box_filter.enabled:=true -p voxel_filter.enabled:=true
```

### Runtime parameters

The next IMU sample or cloud filtering stage after a successful update uses the full new configuration, including a cloud already waiting for deskew motion data.

| Node | Writable parameters |
| --- | --- |
| `/airy_imu_adapter` | `calibration.enabled`, `calibration.rotation_xyzw`, `calibration.linear_acceleration_scale`, `calibration.angular_velocity_bias_rad_s` |
| `/pointcloud_filter` | `box_filter.enabled`, `box_filter.mode`, `box_filter.min_x_m`, `box_filter.max_x_m`, `box_filter.min_y_m`, `box_filter.max_y_m`, `box_filter.min_z_m`, `box_filter.max_z_m`, `voxel_filter.enabled`, `voxel_filter.leaf_size_m` |

```bash
ros2 param set /airy_imu_adapter calibration.enabled false
ros2 param set /pointcloud_filter voxel_filter.leaf_size_m 0.15
ros2 param set /pointcloud_filter voxel_filter.enabled true
```

Use a node's standard `set_parameters_atomically` service for updates that must take effect together, such as moving both bounds of an axis. The node validates the resulting configuration and rejects the entire batch if any value is invalid. Topics, IMU output frame and IMU timestamp checking and deskew settings are startup settings. Runtime changes last for the current process. Set YAML values for future launches, or use the launch arguments for the two filter flags.

The nodes move the received message into the publisher. The buffered IMU makes a separate copy only when its optional legacy output is configured. This avoids extra message copies inside the nodes. Cross-process transport still follows the configured ROS middleware.

### TODO

- **Time synchronization.** Confirm a common time base for Airy per-point timestamps and IMU samples, and measure the clock offset before deciding how to correct it.
- **Deskew comparison.** Compare the current pipeline with scan-internal backward motion compensation using per-point timestamps. Apply deskew at only one stage when integrating with MOLA. [FAST-LIVO2 reference implementation](https://github.com/hku-mars/FAST-LIVO2/blob/main/src/IMU_Processing.cpp)

### Migrating parameter files

In custom YAML, move the former `nav_cloud_deskew` settings under `pointcloud_filter.ros__parameters.deskew`. Put cloud input and output under `pointcloud_filter.ros__parameters.topics`. The former deskew motion inputs, diagnostics, frames and timestamp checks now use the `deskew.` prefix. Configure any robot-specific topic and frame prefixes explicitly in YAML.
