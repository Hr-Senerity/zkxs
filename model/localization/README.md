# 定位

定位采用官方 MOLA 组件，源码由父仓库的 gitlink 锁定到发布标签对应的提交。

| 目录 | 官方版本 | 提交 |
| --- | --- | --- |
| `mola/` | [MOLA 3.6.0](https://github.com/MOLAorg/mola/releases/tag/3.6.0) | `70c0f51` |
| `mola_lidar_odometry/` | [MOLA LiDAR Odometry 3.6.0](https://github.com/MOLAorg/mola_lidar_odometry/releases/tag/3.6.0) | `38b7b12` |
| `mola_state_estimation/` | [MOLA State Estimation 3.4.0](https://github.com/MOLAorg/mola_state_estimation/tree/3.4.0) | `542223e` |

从仓库根目录检出这三个组件及其上游自带子模块。

```bash
git submodule update --init --recursive -- \
  model/localization/mola \
  model/localization/mola_lidar_odometry \
  model/localization/mola_state_estimation
```

当前阶段为源码落位。MOLA 构建依赖解析和 bringup 接线留待定位集成阶段。

## TF 发布归属

| 变换 | 发布方 | 类型 |
| --- | --- | --- |
| `map → odom` | MOLA Smoother | 动态 `/tf` |
| `odom → base_link` | 底盘驱动 `track_sdk` | 动态 `/tf` |
| `base_link → sensor` | 车体描述包 `track_sensor_kit` | 静态 `/tf_static` |

`track_sdk` 同时发布 `/odom`，MOLA 用它融合轮里程计。每条 TF 边由一个发布方负责。 [底盘接口](../drivers/track_sdk/README.md)

## 后续接线

按官方 ROS 2 Smoother 的 REP-105 模式接入 `/odom`，计划使用以下设置。 [MOLA 3.6.0 ROS 2 配置](https://docs.mola-slam.org/latest/mola_ros2_configurations.html)

- 环境变量 `MOLA_ODOM_AS_ROBOT_POSE_OBS=false`、`MOLA_PUBLISH_MAP_TO_ODOM_TF=true`、`MOLA_MAP_TO_ODOM_FRAME=odom_wheels`、`MOLA_MAP_TO_ODOM_CHILD_FRAME=odom`。其中 `odom_wheels` 是轮里程计观测标签，`odom` 是 ROS TF 坐标系。
- 启动参数 `use_state_estimator:=True`、`odom_topic_name:=/odom`、`localization_publish_tf_source:=state_estimation/map_odom`。
- 接线时将 BridgeROS2 的 `rep105_missing_odom_fallback_timeout` 设为 `0`，并核验其它 TF 广播选项。这样底盘 TF 暂时缺失时，MOLA 也不会回退到 `map → base_link`。 [BridgeROS2 3.6.0 参数源码](https://github.com/MOLAorg/mola/blob/70c0f51bd5115c0d9c4b0057e1850ffbfb0ebdd3/mola_bridge_ros2/include/mola_bridge_ros2/BridgeROS2.h)
