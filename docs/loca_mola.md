# MOLA 定位接口

本车采用官方 MOLA Core 3.6.0（`70c0f51`）、LiDAR Odometry 3.6.0（`38b7b12`）和 State Estimation 3.4.0（`542223e`）。当前三个子模块已锁定，定位尚未接入主 launch，也未在 NX 启用。以下话题和服务按根 namespace 写，接入后以实际 ROS 图核对。 [固定版本和 TF 归属](../model/localization/README.md) · [官方 ROS 2 接口](https://docs.mola-slam.org/latest/ros2api.html)

## 本车首批六个 Topic

| 接口 | 类型 | 方向和用途 |
| --- | --- | --- |
| `/rslidar_points` | `sensor_msgs/msg/PointCloud2` | 输入。Airy 原始点云，`frame_id=rslidar`，保留帧戳与逐点 `timestamp`。通过 `lidar_topic_name` 接入，由 MOLA 执行去畸变。 |
| `/rslidar_imu_data_corrected` | `sensor_msgs/msg/Imu` | 输入。由 `date_adapter` 校正，通过 `imu_topic_name` 接入。使用 IMU 去畸变时启用 `use_imu_for_lio:=True`。 |
| `/odom` | `nav_msgs/msg/Odometry` | 输入。未来由 `track_sdk` 发布，带轮速测量源时间戳，父坐标系为 `odom`，子坐标系为 `base_link`。通过 `odom_topic_name` 接入。 |
| `/tf` | `tf2_msgs/msg/TFMessage` | MOLA Smoother 输出动态 `map → odom`，`track_sdk` 发布动态 `odom → base_link`。 |
| `/state_estimation/pose` | `nav_msgs/msg/Odometry` | 输出。Smoother 给出 `base_link` 在 `map` 中的融合位姿及位姿协方差。固定版本桥接器填充 `pose`，速度从 `/odom` 读取。 |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 输出。结合诊断、融合位姿更新时间和 TF 连通性判断定位就绪。Smoother 的 `pose_quality` 在此版本设为常量 `1`。 |

`/tf_static` 由 [track_sensor_kit](../model/vehicle/track_sensor_kit/README.md) 提供 `base_link → sensor` 安装外参，Orbbec 驱动维护相机内部子坐标系。适配时需确认 Airy 和 IMU 的时间基准及逐点时间字段与 MRPT 转换结果一致。 [BridgeROS2 源码](https://github.com/MOLAorg/mola/blob/70c0f51bd5115c0d9c4b0057e1850ffbfb0ebdd3/mola_bridge_ros2/src/BridgeROS2.cpp) · [Smoother 实现](https://github.com/MOLAorg/mola_state_estimation/blob/542223e58981b9d7fc42a0fc8aeba78a10171583/mola_state_estimation_smoother/src/StateEstimationSmoother.cpp)

可选输入包括 `/initialpose`（`geometry_msgs/msg/PoseWithCovarianceStamped`，通常使用 `map`）、GNSS、额外里程计、辅助 IMU 和相机图像。纯定位可通过 `mola_initial_map_mm_file` 加载现有 `.mm`。 [上游传感器及位姿接口](https://docs.mola-slam.org/latest/ros2api.html)

可选输出包括 `/lidar_odometry/pose`、模块状态 `/mola_diagnostics/<模块>/status`（`std_msgs/msg/String`）、`/lidar_odometry/localmap_points`（`sensor_msgs/msg/PointCloud2`）和按需启用的 `/lidar_odometry/deskewed_scan_points`（同为点云）。局部地图默认是点云。加载的地图包含栅格图层时，BridgeROS2 才能发布对应的 `nav_msgs/msg/OccupancyGrid`。 [官方地图接口](https://docs.mola-slam.org/latest/ros2api.html#map-publishing)

## 对外 Service 和 Action

| 首批接口 | 类型 | 请求与用途 |
| --- | --- | --- |
| `/map_save` | `mola_msgs/srv/MapSave` | 传 `map_path` 文件前缀，由运行中的 MapServer 保存地图。 |
| `/map_load` | `mola_msgs/srv/MapLoad` | 传 `map_path` 文件前缀，由运行中的 MapServer 加载地图。 |
| `/relocalize_near_pose` | `mola_msgs/srv/RelocalizeNearPose` | 传带协方差的初始位姿，由 Relocalization 模块在附近搜索。 |
| `/mola_runtime_param_set` | `mola_msgs/srv/MolaRuntimeParamSet` | 传模块配置的 YAML 字符串，修改运行时开关。 |

地图服务的路径在 **MOLA 所在容器**解析。文件前缀不带扩展名，当前 LO 实现使用 `.mm` 和 `.simplemap`。重定位的 `accepted` 表示已受理，实际结果要从定位输出确认。两类服务分别在发现对应模块后注册。 [地图实现](https://github.com/MOLAorg/mola_lidar_odometry/blob/38b7b12a35c0540de339207add2da79fdccd9a81/module/src/LidarOdometry_MapServer.cpp) · [Service 定义](https://github.com/MOLAorg/mola/tree/70c0f51bd5115c0d9c4b0057e1850ffbfb0ebdd3/mola_msgs/srv)

其他官方 Service 有 `/mola_runtime_param_get`（`mola_msgs/srv/MolaRuntimeParamGet`，空请求，读取模块运行时 YAML）和 `/relocalize_from_state_estimator`（`mola_msgs/srv/RelocalizeFromStateEstimator`，空请求，利用状态估计先验，官方示例采用有地理参考的地图和 GNSS）。运行时 get/set 是 MOLA 自有 Service。LO 的 `active` 控制是否处理传感器数据，`mapping_enabled` 控制是否更新局部地图，`generate_simplemap` 控制是否记录关键帧地图。切换 `active` 不等同于清空地图或重置估计器，官方 Bridge 没有独立 `/reset` 业务服务。 [Service 注册](https://github.com/MOLAorg/mola/blob/70c0f51bd5115c0d9c4b0057e1850ffbfb0ebdd3/mola_bridge_ros2/src/BridgeROS2.cpp) · [运行时参数实现](https://github.com/MOLAorg/mola_lidar_odometry/blob/38b7b12a35c0540de339207add2da79fdccd9a81/module/src/LidarOdometry_Parameters.cpp)

当前固定版本的官方定位栈未发现原生 ROS 2 Action Server。`StartMapping`、启动定位和重定位／恢复任务为后续管理层规划，可包装 Service 并跟踪结果，本次没有创建这些 Action。

## 本车后续接线

- **启动待命**。计划以 `start_active:=False` 启动，接线验收时核对传感器、外参和服务就绪。建图时启用处理与地图更新，完成后调用 `/map_save`。
- **纯定位**。先加载先验地图，设置 `mapping_enabled=false`，给初始位姿，再确认融合位姿和 TF 持续更新。
- **TF 归属**。Smoother 使用 `MOLA_ODOM_AS_ROBOT_POSE_OBS=false`、`MOLA_PUBLISH_MAP_TO_ODOM_TF=true`、`MOLA_MAP_TO_ODOM_FRAME=odom_wheels`、`MOLA_MAP_TO_ODOM_CHILD_FRAME=odom`，由 `localization_publish_tf_source:=state_estimation/map_odom` 选择 TF 来源。将 BridgeROS2 的 `rep105_missing_odom_fallback_timeout` 设为 `0`，以保持底盘暂时缺失时的 TF 发布边界。 [官方 Smoother 接线](https://docs.mola-slam.org/latest/mola_ros2_configurations.html)

[OmniFleet 与本车版本差异](mola_diff.md)
