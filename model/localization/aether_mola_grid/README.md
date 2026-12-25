# MOLA 二维占据栅格

`aether_mola_grid` 是独立 ROS 2 节点。由操作者在 core 容器内手动启动。

```bash
source /workspace/aether/install/robot_core/setup.bash
ros2 launch track_launch mola_grid.launch.py
```

MOLA 源码随主仓维护。Core 的 colcon 构建包含 `mola_msgs` 和本包。

## 输入与投影

Track 默认接收高度在地图坐标系 0.05–0.50 m、距雷达水平距离至少 0.25 m 的有效回波。射线只更新实际经过的栅格，遇到同帧较近回波即停止。

| 水平距离 | 终点与沿途处理 |
| --- | --- |
| 0.25–20 m（含 20 m） | 终点标为占据，沿途标为空闲。 |
| 超过 20 m 至 25 m（含 25 m） | 沿途标为空闲，保留回波终点原值。 |
| 超过 25 m | 射线截到 25 m，截断处不生成障碍。25 m 外保持原值。 |

无有效观测的方向保留原值。白色表示栅格有空闲证据，通行还需结合车辆轮廓与实时障碍判断。以上距离仅适用于二维栅格，MOLA 上游滤掉的点不会参与投影。

- 固定 LO 3.6.0 通过 `MOLA_LO_PUBLISH_DESKEWED_SCANS=true` 启用默认输入 `/lidar_odometry/deskewed_scan_points`。LO 将扫描点投影到其发布参考系，官方 ROS launch 的 `mola_lo_reference_frame` 默认为 `map`，裸 pipeline 默认回退到 `odom`。Bridge 用 `MOLA_ROS2_PUBLISH_IN_SIM_TIME=true` 保留扫描观测时间，此选项在官方 ROS YAML 默认开启，和 ROS 节点的 `use_sim_time` 参数独立。保持扫描和 TF 时间域一致。 [MOLA ROS 2 接口](https://docs.mola-slam.org/latest/ros2api.html#published-topics) · [固定版发布实现](https://github.com/MOLAorg/mola_lidar_odometry/blob/38b7b12a35c0540de339207add2da79fdccd9a81/module/src/LidarOdometry_Publish.cpp)
- 节点用扫描消息的时间戳查询 `map → lidar_link` 作为射线起点。点云已经在 `map` 时直接使用坐标，否则按同一时刻查找并转换其 `frame_id`。最新扫描等待 TF 的上限默认为 0.20 s，未取得该时刻的变换则跳过。
- 输出 `/map` 为可靠、持久的 `nav_msgs/msg/OccupancyGrid`，保留最后一次发布供晚加入的订阅者获取。每帧只在射线经过的格子清空，同帧真实回波格阻断清障。未知、空闲和占据分别是 `-1`、`0` 和 `100`。范围、高度、点和射线限额以及更新频率可用 `params_file:=/绝对路径/参数.yaml` 调整。 [默认参数](../../launch/track_launch/robot_core/config/function/mola_grid.yaml)
- 新建栅格固定 0.05 m。首帧有效观测的雷达原点、占据点和清空射线按轴确定外框，每侧留 10%，且至少 1 m。无有效观测时只有全未知占位图。观测接近任一边缘 10 格时按 64 格块扩容，保持原格的世界坐标和 `map_load_time`。每边最多 2048 格，超出可容纳的证据记警告并跳过该帧。

## 地图版本服务

| 服务 | 类型 | 行为 |
| --- | --- | --- |
| `/aether_mola_grid/save_map` | `aether_mola_grid/srv/MapVersion` | 请求 `map_id`、`version`，应答 `success`、`error_message`。将当前二维快照和 MOLA 三维文件保存为同一不可覆盖版本。 |
| `/aether_mola_grid/load_map` | `aether_mola_grid/srv/MapVersion` | 预检文件和校验和，再请求 MOLA 加载。收到成功应答才发布对应二维图并冻结栅格。 |
| `/aether_mola_grid/new_map` | `std_srvs/srv/Trigger` | 清空二维图、开启实时更新，只接收新会话开始时间之后的点云。 |

默认目录为 `/workspace/aether/maps/mola_grid/<map_id>/<version>/`。每个版本包含 `mola.mm`、`mola.simplemap`、`map.yaml`、`map.pgm` 和 `manifest.json`。同一目录的临时版本在文件齐备、MOLA 返回成功并完成校验和后才原子改名。MOLA 与栅格节点需要看到相同的容器内绝对路径。PGM 使用 Nav2 trinary 格式。若 MOLA 启用了 `MOLA_SIMPLEMAP_GENERATE_LAZY_LOAD=true`，外部观测文件需要操作方单独备份和恢复至原引用位置。要得到自包含版本，请保持该选项为 `false`。本包归档和校验上述五个文件。

保存几何覆盖全部空闲和占据格，每轴两侧各保留向上取整的 10% 未知格。边距不足时在原画布外补未知格，含边距超过每边 2048 格时拒绝保存。裁剪后的原点写入 `map.yaml`；在线建图继续保留当时的格与绑定。旧版本仍按档案的分辨率和几何加载。

1. **保存前**，暂停导航和 MOLA LO 的地图更新，等当前点云处理完，再调用栅格保存服务。栅格节点在提交时调用 MOLA `/map_save`。
2. **加载前**，暂停导航和 MOLA LO，使用栅格加载服务。栅格只在 MOLA 成功后替换旧图。服务失败时保持停航，因为 MOLA `/map_load` 失败可能已经清空其内部地图。请求超时后，在前一 MOLA 请求结束前，服务拒绝进一步的版本操作。
3. **恢复定位**，由操作者通过 `/initialpose` 或 MOLA 重定位接口给定先验，启用定位并等待新 TF，再恢复导航。导航通过 `ros2 launch track_launch navigation.launch.py map_topic:=/map` 使用栅格图，省略 `map_file` 以保持 `/map` 只有该节点发布。
4. **新建地图**，先协调 MOLA 新会话，再调用 `new_map` 恢复实时建图。栅格服务只负责二维图和配套文件。

```bash
ros2 service call /aether_mola_grid/save_map aether_mola_grid/srv/MapVersion "{map_id: site_a, version: v1}"
ros2 service call /aether_mola_grid/load_map aether_mola_grid/srv/MapVersion "{map_id: site_a, version: v1}"
ros2 service call /aether_mola_grid/new_map std_srvs/srv/Trigger "{}"
```
