# robot_core 容器环境

Jetson Orin NX 的 `linux/arm64`、Ubuntu 24.04、ROS 2 Jazzy 环境。镜像按包安装 Nav2 定位、规划和控制组件，以及 SLAM Toolbox、`robot_localization`、Fast DDS 和串口相关依赖。Nav2 软件包范围避开 `nav2_bringup` 所带的 Gazebo 仿真依赖。底盘、雷达、相机的项目驱动与设备 SDK 接入，以及导航和网关启动入口留待对应模块实现。

从仓库根目录执行，要求 Docker Engine 和 Compose v2.24.4 或更新版本。

```bash
docker compose --project-directory . -f docker/robot_core/compose.yaml config --quiet
docker compose --project-directory . -f docker/robot_core/compose.yaml build
docker compose --project-directory . -f docker/robot_core/compose.yaml run --rm robot_core
```

容器默认进入 shell，继承 ROS 镜像的 Jazzy 环境入口。默认服务使用 `runc`，以 UID/GID `1000:1000` 运行，无设备映射及对外端口。它和 `vision` 使用 Fast DDS UDP，默认 ROS 域为 `42`。

## 配置叠加

从仓库根目录保留 `--project-directory .`，将所需的 `-f` 放在 `build`、`config` 或 `run` 前。先加载 `compose.yaml`，再按需加载下面的文件。

| 配置 | 使用条件 |
| --- | --- |
| `compose.host.yaml` | 工程局域网调试。开发电脑上的 RViz2 和容器用同一 ROS 域。 |
| `compose.serial.yaml` | 实机串口。`BASE_SERIAL` 是 NX 上的设备路径，`BASE_SERIAL_GID` 是其数字组 ID，可用 `stat -Lc '%g' "$BASE_SERIAL"` 查询。只映射 `/dev/robot-base`，保留容器非特权模式。拔插后检查设备映射，必要时重新创建容器。 |
| `compose.field.yaml` | 现场隔离网络。预先建立传感器 Docker 网络，例如独立网口或 VLAN 上的 macvlan，填写 `ROBOT_SENSOR_NETWORK`（默认 `zkxs_sensors`）、`ROBOT_SENSOR_IP` 和 `ROBOT_LAN_BIND_IP`。仅映射网关预留的容器端口 `8080`，宿主端口由 `ROBOT_GATEWAY_PORT` 指定。 |

现场配置与 host 配置分别使用。现场 Fast DDS 只用 `robot_ros` 的 `172.30.108.2`，图像和检测结果留在内部网络。若子网冲突，同时修改现场 Compose 中的子网、容器地址和 `fastdds-field.xml` 的地址。感知网的传感器发现、目标地址及网关监听仍需到货后核对。串口映射和设备组作用于整个 `robot_core`，容器内按进程限制串口权限需另行配置用户与组。

## 与 vision 合用

两个分支的文件都进入同一工作树后，从仓库根目录执行。

```bash
docker compose --project-directory . -p zkxs \
  -f docker/robot_core/compose.yaml -f docker/vision/compose.yaml config --quiet
docker compose --project-directory . -p zkxs \
  -f docker/robot_core/compose.yaml -f docker/vision/compose.yaml build
```

两服务共用项目内的 `robot_ros`。进行工程局域网联调时，两边都加载各自的 `compose.host.yaml`。NX 的 Docker 安装版本需核对 L4T 36.4.3 的兼容性。
