# MOLA 版本与 OmniFleet 差异

对照对象是 OmniFleet `main` 固定提交 `e0ee21a` 和 `zkxs` 在 `1c67593` 已选定的官方子模块。OmniFleet 的版本号来自该快照的包清单，表示其基线。下表中的本车版本对应 Git 子模块固定提交。

| 组件 | OmniFleet 基线 | 本车官方版本 |
| --- | --- | --- |
| MOLA Core / BridgeROS2 | 3.2.1 | [3.6.0，`70c0f51`](https://github.com/MOLAorg/mola/releases/tag/3.6.0) |
| LiDAR Odometry | 3.2.0 | [3.6.0，`38b7b12`](https://github.com/MOLAorg/mola_lidar_odometry/releases/tag/3.6.0) |
| State Estimation | 2.4.2 | [3.4.0，`542223e`](https://github.com/MOLAorg/mola_state_estimation/tree/3.4.0) |

在 `zkxs` 的上述提交中，这三个子模块与所选官方提交一致。仓库已有 Airy、`date_adapter` 和车体静态外参包，定位仍处于源码落位阶段。两套 MOLA 都有建图、先验地图定位、去畸变和过载时优先处理新扫描的能力。具体丢帧条件、先验与调度各自以配置和实现为准。 [OmniFleet 源码目录](https://github.com/TerryHank/omnifleet-Robot/tree/e0ee21a3f83f0c4e725f857c0456ffd10fae6fbc/src/localization/omnifleet_mola) · [本车定位状态](../model/localization/README.md)

## OmniFleet 的定制行为

| 环节 | OmniFleet `e0ee21a` |
| --- | --- |
| 轮里程计先验 | 定制的 Simple 状态估计器按时间戳取轮里程计增量，为 LiDAR 配准提供运动先验，测试覆盖了同一段轮速增量重复计入的情况。 [Simple 源码](https://github.com/TerryHank/omnifleet-Robot/blob/e0ee21a3f83f0c4e725f857c0456ffd10fae6fbc/src/localization/omnifleet_mola/mola_state_estimation_simple/src/StateEstimationSimple.cpp) |
| 输入帧龄 | LO 处理时用 `MOLA_LIDAR_MAX_AGE_MS` 检查输入年龄。快照中记录的实车配置为 **300 ms**。 [扫描处理](https://github.com/TerryHank/omnifleet-Robot/blob/e0ee21a3f83f0c4e725f857c0456ffd10fae6fbc/src/localization/omnifleet_mola/mola_lidar_odometry/module/src/LidarOdometry_ProcessScan.cpp) · [实车配置](https://github.com/TerryHank/omnifleet-Robot/blob/e0ee21a3f83f0c4e725f857c0456ffd10fae6fbc/src/localization/omnifleet_mola/mola_state_estimation_simple/config/tracked-integrated-live-runtime.json) |
| 发布与执行器 | 导航点云的生成和发布有异步路径。Bridge 将 IMU、诊断、控制服务和地图发布分配给独立执行器，以减轻接收链路被耗时操作阻塞的影响。 [Bridge 源码](https://github.com/TerryHank/omnifleet-Robot/blob/e0ee21a3f83f0c4e725f857c0456ffd10fae6fbc/src/localization/omnifleet_mola/mola_bridge_ros2/src/BridgeROS2.cpp) · [LO 发布源码](https://github.com/TerryHank/omnifleet-Robot/blob/e0ee21a3f83f0c4e725f857c0456ffd10fae6fbc/src/localization/omnifleet_mola/mola_lidar_odometry/module/src/LidarOdometry_Publish.cpp) |
| 切图与重置 | 切图、重定位和重置涉及淘汰旧扫描、清理 ICP 续算状态，并记录丢帧、积压或配准预算等诊断。 [地图处理](https://github.com/TerryHank/omnifleet-Robot/blob/e0ee21a3f83f0c4e725f857c0456ffd10fae6fbc/src/localization/omnifleet_mola/mola_lidar_odometry/module/src/LidarOdometry_MapServer.cpp) · [扫描处理](https://github.com/TerryHank/omnifleet-Robot/blob/e0ee21a3f83f0c4e725f857c0456ffd10fae6fbc/src/localization/omnifleet_mola/mola_lidar_odometry/module/src/LidarOdometry_ProcessScan.cpp) |
| ICP 预算 | 提供超时后保留配准候选并由后续扫描续算的路径。快照中实车配置的 `MOLA_ICP_MAX_TIME_MS=0`，该预算限制关闭。 [扫描处理](https://github.com/TerryHank/omnifleet-Robot/blob/e0ee21a3f83f0c4e725f857c0456ffd10fae6fbc/src/localization/omnifleet_mola/mola_lidar_odometry/module/src/LidarOdometry_ProcessScan.cpp) · [实车配置](https://github.com/TerryHank/omnifleet-Robot/blob/e0ee21a3f83f0c4e725f857c0456ffd10fae6fbc/src/localization/omnifleet_mola/mola_state_estimation_simple/config/tracked-integrated-live-runtime.json) |
| 点云与地图缓存 | 车端导航点云节点硬编码车体裁剪范围。LO 管线复用关键帧邻域缓存，例如关键帧的 KD-tree 和协方差。 [GICP 管线](https://github.com/TerryHank/omnifleet-Robot/blob/e0ee21a3f83f0c4e725f857c0456ffd10fae6fbc/src/localization/omnifleet_mola/mola_lidar_odometry/pipelines/lidar3d-gicp.yaml) [导航点云裁剪](https://github.com/TerryHank/omnifleet-Robot/blob/e0ee21a3f83f0c4e725f857c0456ffd10fae6fbc/src/sensing/omnifleet_sensor_processing/src/nav_cloud_deskew.cpp) |
| 模块查找 | 实车配置通过 `MOLA_MODULES_LIB_PATH` 与部署库路径指定模块来源，含车端安装目录。 [模块加载器](https://github.com/TerryHank/omnifleet-Robot/blob/e0ee21a3f83f0c4e725f857c0456ffd10fae6fbc/src/localization/omnifleet_mola/mola_launcher/src/MolaDLL_Loader.cpp) · [实车配置](https://github.com/TerryHank/omnifleet-Robot/blob/e0ee21a3f83f0c4e725f857c0456ffd10fae6fbc/src/localization/omnifleet_mola/mola_state_estimation_simple/config/tracked-integrated-live-runtime.json) |

应用层还有单独的 `current_pose.py`，用 LiDAR 位姿和源时间对齐的轮位移发布 `/localization/current_pose`，可选广播 TF。供中央配准使用的点云／关键帧导出由独立工具提供。本车当前适配入口为官方 Smoother 的融合位姿及 `map → odom`。 [位姿桥](https://github.com/TerryHank/omnifleet-Robot/blob/e0ee21a3f83f0c4e725f857c0456ffd10fae6fbc/src/localization/omnifleet_localization/scripts/current_pose.py) · [配准点云导出](https://github.com/TerryHank/omnifleet-Robot/blob/e0ee21a3f83f0c4e725f857c0456ffd10fae6fbc/src/system/omnifleet_alignment_cloud/export_keyframes.cpp)

## 本车所选官方版本的相关能力

- 官方 LO 3.6.0 有默认开启的陀螺仪 ICP 旋转先验，以及停滞恢复时从最近一次已配准位姿重启的逻辑。两项是上游实现。 [LO 3.6.0 发布说明](https://github.com/MOLAorg/mola_lidar_odometry/releases/tag/3.6.0)
- 官方 BridgeROS2 可按里程计话题选择平面轮里程计或完整位姿观测。后续本车将用 Smoother 直接提供 `map → odom`，并关闭缺失底盘 TF 时的 REP-105 回退。 [Core 3.6.0 发布说明](https://github.com/MOLAorg/mola/releases/tag/3.6.0) · [本车接口和接线](loca_mola.md)

对比来自固定源码和配置。两套实现的延迟、丢帧率及精度仍需在相同的 NX、点云、IMU 和轮里程计输入下实测。
