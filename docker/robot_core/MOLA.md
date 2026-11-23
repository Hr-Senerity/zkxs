# 构建并启动锁定版 MOLA

在现有 Ubuntu 24.04 ARM64 / ROS 2 Jazzy core 容器中从工作区根目录执行。先在 Git 宿主工作树检出项目锁定的三个子模块及其嵌套子模块。

```bash
git submodule update --init --recursive -- \
  model/localization/mola model/localization/mola_lidar_odometry \
  model/localization/mola_state_estimation
docker exec -w /workspace/zkxs zkxs-dev-robot_core-1 bash docker/robot_core/build-mola.sh
```

构建入口将 Core、LiDAR Odometry、State Estimation 和所需包安装到 `install/robot_core`。源版本由仓库 gitlink 锁定。额外源码由 [源文件锁](mola-sources.lock) 固定为 mola_common 0.7.0、mola_imu_preintegration 3.1.0、mp2p_icp 3.2.0 和对应 robin-map，下载后比对 SHA-256。[Noble ARM64 包版本锁](mola-apt-noble-arm64.lock) 包括实际使用的 MRPT、GTSAM、Boost 和 mrpt_nav_interfaces。APT 只下载，依赖解包到 `install/robot_core/_mola_deps/<锁摘要>`。ROS 系统安装无需写入。

构建脚本从固定子模块提交提取 BridgeROS2 到生成目录，应用 [F1 发布补丁](mola-bridge-deskewed-events.patch)。更新该补丁后重新执行本页构建入口。上游子模块保持原提交。只有 `lidar_odometry/deskewed_scan` 使用事件发布；其积压队列最多保留两帧，另可有一帧正在发送。队列溢出丢弃最旧待发帧，`/diagnostics` 中的 `<bridge>/deskewed_scan` 报告队列深度、溢出丢弃及发布错误累计值。

下载缓存位于 `build/robot_core/_mola_inputs/<锁摘要>/cache`。离线可预置同名且版本匹配的 `.deb` 与 `name.tgz`，其中 `name` 见源文件锁。若软件源轮换后移除已锁版本，从已批准的镜像快照或已有的可信缓存补齐相同版本，再执行构建。全部构建通过后更新 `_mola_deps/current`，MOLA 独立 launch 从该前缀加载动态依赖。

```bash
source /opt/ros/jazzy/setup.bash
source install/robot_core/local_setup.bash
ros2 launch track_launch mola.launch.py
```

独立 MOLA 入口默认待命。Nav2 保持暂停，直至收到当前坐标基准下的新配准扫描、可用的 TF 链及匹配栅格。Smoother 可以在只有轮里程计时提前提供预测输出，单独看到 TF 不能判定 LiDAR 已完成配准。

### 隔离验收入口

测试域须与车载业务域不同。下列入口各在一个配置相同环境的 shell 中运行。为栅格的 `map_root` 指定隔离测试目录，Nav2 在验证地图接收时省略 `map_file`，由独立栅格提供唯一的 `/map`。测试使用合成输入或离线录包，保持底盘驱动和速度仲裁输出链关闭。

```bash
export ROS_DOMAIN_ID=183
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch track_launch date_adapter.launch.py
ros2 launch track_launch mola.launch.py
ros2 launch track_launch mola_grid.launch.py params_file:=/tmp/isolated-grid.yaml
```

先订阅滤后点云、校正 IMU、MOLA 去畸变点云、`/tf` 和 `/map`。由测试输入提供带源时间戳的点云、IMU、`/odom`、`odom → base_link` 和 `base_link → rslidar`。车端业务接入之前，通过 MOLA 运行时服务配置和启停建图模式，并通过独立栅格的 `save_map`、`load_map` 验证配对文件。建图时可开启关键帧记录，配对保存包含 `mola.simplemap`。车端配置将 MOLA 退出时的散文件输出置空。

地图接口验收可仅启动 Nav2 的两套代价地图，使用工作区 `nav2.yaml` 中已有的两个命名空间。检查全局静态层接收 `/map`，同时订阅局部层的 `costmap_updates` 观察障碍格。切换时先将 Nav2 测试节点置为 Inactive，再停 MOLA 扫描处理并加载地图，随后以对应地图的初始位姿重定位。收到切换后采集且配准成功的去畸变帧、该帧时间可查的 TF 链和目标版本栅格后，恢复代价地图。此流程核对地图与 TF 就绪顺序，任务拒绝由未来任务执行器验收。
