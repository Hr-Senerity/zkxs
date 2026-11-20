# date_adapter

C++ nodes for the RoboSense Airy IMU, lidar deskew and generic ROS 2 point cloud filtering. The YAML files in `config/` install under `share/date_adapter/config`.

| Executable | Inputs with default names | Outputs with default names | Configuration |
| --- | --- | --- | --- |
| `airy_imu_adapter_node`, `airy_imu_adapter_buffered` | `/rslidar_imu_data` (`sensor_msgs/msg/Imu`) | `/rslidar_imu_data_corrected` (`sensor_msgs/msg/Imu`) | `airy_imu_adapter.yaml` |
| `nav_cloud_deskew` | `/rslidar_points` (`PointCloud2`), external TF, and in IMU mode `/rslidar_imu_data_corrected` (`Imu`) and `/lidar_odometry/pose` (`Odometry`) | `/navigation/deskewed_points` (`PointCloud2`), `/navigation/deskew_status` (`std_msgs/msg/String`) | `nav_cloud_deskew.yaml` |
| `pointcloud_filter_node` | `/rslidar_points` (`sensor_msgs/msg/PointCloud2`) | `/rslidar_points_filtered` (`sensor_msgs/msg/PointCloud2`) | `pointcloud_filter.yaml` |

### Airy IMU

Both executables use the node name `airy_imu_adapter`. Use one for a given output topic. Configure rotation as XYZW, a linear acceleration scale, and XYZ gyro bias in rad/s. The buffered executable also accepts `legacy_output_topic` for an optional second output. The original input timestamp is carried through. `airy_imu_calibration.yaml` is a historical calibration for OmniFleet vehicle 104. Confirm calibration on this vehicle before applying it.

### Lidar deskew

Input requires scalar FLOAT32/FLOAT64 fields named `x`, `y`, `z` and `timestamp`. Per-point timestamps are in seconds and must already use the same clock as the motion input. The output is the original deskew format of XYZ-only FLOAT32 in `map_frame`, stamped at the scan midpoint. In IMU mode the node reads the existing `base_frame` to `sensor_frame` TF and uses gyroscope and odometry samples. In TF mode it uses existing `map_frame` to `sensor_frame` transforms at the scan endpoints. The node only listens to TF.

The local YAML sets explicit topics and frames. Without the YAML, setting `OMNIFLEET_ROBOT_ID` or the `robot_id` parameter gives the legacy prefixed defaults. The YAML also configures the maximum scan duration, optional age and non-increasing timestamp checks, and TF wait timeout.

### Box and Voxel

Both filters are independently enabled and default to off. With both enabled, Box runs first. Box uses inclusive XYZ limits in the input frame, and the mode selects whether to retain the inside or outside. Voxel uses a positive leaf size in meters and retains the first point in each voxel in source row order.

The filter handles organized and unorganized clouds including row padding. XYZ must be scalar FLOAT32 or FLOAT64. With either filter enabled it removes non-finite XYZ, emits a packed unorganized cloud, and copies each surviving point record verbatim, including any ring, intensity or time fields and per-record padding. The header, field layout, byte order and density flag are preserved. With both disabled it passes through the full message as received. Invalid configuration fails at startup. Invalid cloud layout or a coordinate outside the voxel index range drops that message with a throttled warning.

To remove points around the vehicle in sensor coordinates or retain raw fields, use the raw cloud as the input. To filter deskewed XYZ in map coordinates, set the filter input to `/navigation/deskewed_points`. The deskew node itself performs no Box, range or Voxel filtering.

```bash
ros2 run date_adapter pointcloud_filter_node --ros-args --params-file \
  "$(ros2 pkg prefix --share date_adapter)/config/pointcloud_filter.yaml"
```
