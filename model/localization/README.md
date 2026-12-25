# 定位

Track 定位使用 `/lidar/points_filtered` 和 `/lidar/imu`。Airy 与 MID-360S 各自提供逐点时间和同源 IMU。车身 Box、5 cm 体素由上游完成，MOLA 保留自适应裁剪并执行一次去畸变。Grid 和全局代价地图消费 `/lidar_odometry/deskewed_scan_points`。安装外参见 [Sensor Kit](../vehicle/track_sensor_kit/README.md)。历史录包与独立示例须另核话题、IMU 单位和时基。

MOLA 组件作为普通文件随 Aether OS 维护。下表为初始上游版本，后续以 Aether OS 源码提交为准。

| 目录 | 官方版本 | 提交 |
| --- | --- | --- |
| `mola/` | [MOLA 3.6.0](https://github.com/MOLAorg/mola/releases/tag/3.6.0) | `70c0f51` |
| `mola_lidar_odometry/` | [MOLA LiDAR Odometry 3.6.0](https://github.com/MOLAorg/mola_lidar_odometry/releases/tag/3.6.0) | `38b7b12` |
| `mola_state_estimation/` | [MOLA State Estimation 3.4.0](https://github.com/MOLAorg/mola_state_estimation/tree/3.4.0) | `542223e` |

车端入口读取 `model/launch/track_launch/robot_core/config/function/mola.yaml`。运行库由 [Core 统一构建](../../docker/robot_core/README.md#mola-运行与隔离验收) 安装到 `install/robot_core`。直接编辑此目录树中的源码，保留相应许可证和上游说明。

```bash
cd /workspace/aether
source /opt/ros/jazzy/setup.bash
source install/robot_core/local_setup.bash
ros2 launch track_launch mola.launch.py
```

## TF 发布归属

| 变换 | 发布方 | 类型 |
| --- | --- | --- |
| `map → odom` | MOLA Smoother | 动态 `/tf` |
| `odom → base_link` | 底盘驱动 `track_sdk`，待接入 | 动态 `/tf` |
| `base_link → sensor` | 车体描述包 `track_sensor_kit` | 静态 `/tf_static` |

MOLA Smoother 使用 `/odom` 作轮里程计输入。实车由 `track_sdk` 提供 `/odom` 及其同戳动态 TF，隔离验收使用合成输入。每条 TF 边由一个发布方负责。 [底盘接口](../drivers/track_sdk/README.md)

## 车端接线

按官方 ROS 2 Smoother 的方式接入 `/odom`，车端配置使用以下设置。 [MOLA 3.6.0 ROS 2 配置](https://docs.mola-slam.org/latest/mola_ros2_configurations.html)

- 环境变量 `MOLA_ODOM_AS_ROBOT_POSE_OBS=false`、`MOLA_PUBLISH_MAP_TO_ODOM_TF=true`、`MOLA_MAP_TO_ODOM_FRAME=odom_wheels`、`MOLA_MAP_TO_ODOM_CHILD_FRAME=odom`。其中 `odom_wheels` 是轮里程计观测标签，`odom` 是 ROS TF 坐标系。
- 启动参数 `use_state_estimator:=True`、`odom_topic_name:=/odom`、`odom_sensor_label:=odom_wheels`、`localization_publish_tf_source:=state_estimation/map_odom`。
- `publish_localization_following_rep105:=False` 通过 `MOLA_LOCALIZ_USE_REP105` 禁用 BridgeROS2 自行拼接及回退。Bridge 仅转发选定来源已计算的 `map → odom`。底盘仍须提供 `odom → base_link` 才能形成完整 TF 链。 [BridgeROS2 3.6.0 源码](https://github.com/MOLAorg/mola/blob/70c0f51bd5115c0d9c4b0057e1850ffbfb0ebdd3/mola_bridge_ros2/src/BridgeROS2.cpp)
