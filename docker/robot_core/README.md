# robot_core 容器环境

目标为 Jetson Orin NX，容器使用 ARM64 Ubuntu 24.04 和 ROS 2 Jazzy。镜像包含 Nav2 定位、规划和控制组件、SLAM Toolbox、`robot_localization`、Fast DDS、Python 串口库及 `v4l-utils`。Compose 默认运行等待进程，可用 `exec robot_core bash` 进入容器。

## Jetson 开发容器

以下独立等待容器供首次构建使用。联合部署的日常常驻由 [main 的双容器 systemd 单元](https://github.com/Hr-Senerity/zkxs/blob/main/README.md#jetson-双容器部署)统一管理。使用同一工作树切换启动方式时，先停止独立实例。

单独调试 Core 时，在 NX 以开发用户检出 `dev/robot_core`，例如 `/home/nvidia/zkxs-dev/robot_core`。工作树需可由容器的 UID/GID `1000:1000` 写入。开发覆盖将当前检出目录绑定到 `/workspace/zkxs`，从该目录查找 `model/` 和 Core 的 colcon 模板。DDS 和设备映射沿用基础配置。

使用独立的 USB 投影目录和 Compose 项目，便于同时保留其他实例。以下命令假定已有 Jetson 本地镜像，并使用独立的 USB 投影定时器。

```bash
cd /home/nvidia/zkxs-dev/robot_core
export ROBOT_USB_DEV_DIR=/dev/zkxs-robot-core-dev-worktree
export ROBOT_CORE_IMAGE=zkxs/robot_core:jazzy-arm64-usb-check
sudo install -D -m 0644 docker/robot_core/deploy/project-usb-devices.sh \
  /run/zkxs-dev-robot-core/project-usb-devices.sh
sudo env ROBOT_USB_DEV_DIR="$ROBOT_USB_DEV_DIR" \
  bash /run/zkxs-dev-robot-core/project-usb-devices.sh
sudo systemd-run --unit=zkxs-dev-robot-core-usb --property=StartLimitIntervalSec=0 \
  --on-active=1s --on-unit-inactive=1s --timer-property=AccuracySec=250ms \
  --setenv=ROBOT_USB_DEV_DIR="$ROBOT_USB_DEV_DIR" \
  /bin/bash /run/zkxs-dev-robot-core/project-usb-devices.sh
docker compose --project-directory "$PWD" -p zkxs-dev-robot-core \
  -f docker/robot_core/compose.yaml -f docker/robot_core/compose.dev.yaml \
  up -d --no-build --pull never robot_core
```

开发实例为 `zkxs-dev-robot-core-robot_core-1`。已存在且运行的开发 USB 定时器可继续使用。独立投影目录和临时定时器在 Jetson 重启后需要重新建立。

### Orbbec 源码

`model/drivers/OrbbecSDK_ROS2` 使用官方 Git 子模块，跟踪 `v2-main`，实际检出由父仓库的 gitlink 固定。每次切换或拉取分支后，在 Jetson 的检出目录执行：

```bash
git submodule update --init --recursive
```

容器内从 `/workspace/zkxs` 使用 colcon 模板。`packages-up-to` 显式选择 `track_launch`、设备包和 Nav2 实车所需组件，安装在 `install/robot_core`。镜像提供外部依赖，Nav2 由 `model/planning/navigation2` 固定源码提供。

```bash
COLCON_DEFAULTS_FILE="$PWD/docker/robot_core/colcon-defaults.yaml" colcon build
```

## 网络

`robot_core` 默认使用 `network_mode: host`。应用直接通过 NX 的接口、地址和路由通信。网关由应用选择监听地址和端口，端口与宿主进程共用。LAN 访问范围由应用监听配置和 NX 防火墙决定。ROS 默认使用域 `42` 和 Fast DDS UDPv4。开发电脑上的 RViz2 使用相同域，并需要局域网允许 DDS 发现和流量。

## Orbbec 设备权限与恢复

联合部署时，在 [docker/zkxs.env](../zkxs.env) 设置 `ROBOT_ORBBEC_SERIAL` 为实际 Gemini 345Lg 的 USB 序列号，`ROBOT_USB_USER_GID` 为宿主设备组的数字 GID（NX 上核对 `getent group plugdev`，默认 46）。重新部署后，USB 投影服务仅对 `2bc5:0813` 且序列匹配的 USB 总线字符设备更新设备组和 `0660` 权限，重新枚举后亦如此。V4L2 节点和其他 USB 设备沿用原权限。

core 主 launch 只待命。调试相机时，在 core 容器内加载 `/workspace/zkxs/install/robot_core/setup.bash` 后，运行 `ros2 launch track_launch orbbec.launch.py`。独立入口使用 V4L2，保留 `/camera` 命名空间。子进程退出时独立入口最多重试两次，每次间隔两秒。用 Ctrl+C 停止独立入口。验证恢复时，订阅彩色和深度话题确认收到新帧。 [相机启动参数](../../model/launch/track_launch/README.md)

Fast DDS 从只读挂载的 `config/fastdds/profiles.xml` 在进程启动时加载配置。两个容器从同一工作树启动时共用这份文件。若从不同检出目录启动，用同一个绝对目录设置 `ZKXS_FASTDDS_CONFIG_DIR`，该目录须包含 `profiles.xml`。已有容器首次接入挂载需重建一次。之后在宿主编辑 XML，重启相关 ROS 2 进程即可，无需重建容器或镜像。

## USB 设备

普通程序直接使用 NX 当时分配的路径。宿主服务扫描并更新专用设备目录，典型刷新周期约 1 秒，插拔期间容器保持运行。设备卸载后，已经打开旧设备的应用需要关闭旧句柄，并在设备重新出现后打开当前路径。

| 宿主和容器使用相同的路径 | 范围 |
| --- | --- |
| `/dev/ttyUSB*`、`/dev/ttyACM*` | 已由 Linux 驱动识别的 USB 串口，可同时出现多个。 |
| `/dev/video*` | USB 托管的 V4L2 字符设备，包括能以 V4L2 打开的深度相机。 |
| `/dev/bus/usb/BBB/DDD` | USB 用户态工具使用的总线字符节点，含集线器和内置 USB 设备。设备号随重新枚举变化。 |
| `/dev/serial/by-id/`、`/dev/serial/by-path/`、`/dev/v4l/by-id/`、`/dev/v4l/by-path/` | 宿主 udev 已生成的链接，目标须为上述已映射的节点。 |

可选的 `ROBOT_STM32_BY_ID=/dev/serial/by-id/<设备链接>` 为有固定路径需求的调用提供 `/dev/robot-base`。也接受宿主创建的 `/dev/serial/by-path/...`。其他设备自动出现，无需逐台配置。Linux 缺少设备驱动或者 udev 没有生成某种链接时，容器也没有对应节点或链接。

专用目录 `/dev/zkxs-robot-core-dev` 在宿主 devtmpfs 上硬链接设备，保留其所有者、模式和 ACL。容器把该目录只读挂到 `/dev`，使用 UID/GID `1000:1000`，并补充 NX 的 `dialout`、`video`、`plugdev` 组。设备 cgroup 允许 USB 串口、V4L2 和 USB 总线的动态次设备号读写。能否打开节点仍受宿主设备权限限制。需要 USB 控制或写访问时，按设备用途在宿主配置 udev 权限，并核对 UID/GID 或 ACL。改变同一设备节点的权限会反映到容器。变更容器补充组需一次重建。

容器维持非特权、无附加 capabilities 和 `no-new-privileges`。专用目录只包含上述 USB 类设备和基础字符设备，宿主磁盘、板载串口和 CSI 节点不在其中。每个独立部署使用自己的目录及 PTY 实例，`/dev/shm` 由容器使用专用 tmpfs。交互终端使用 `docker compose exec`，启动一次性任务时用 `run -T`。

## 旧单容器部署参考

常用 Orin NX 双容器安装、更新和启停从 [main 部署入口](https://github.com/Hr-Senerity/zkxs/blob/main/README.md#jetson-双容器部署)开始。以下命令用于旧版独立 core 或隔离设备验证。`zkxs-robot-core.service` 与联合 `zkxs.service` 互斥。联合部署仍使用本目录的 USB 投影服务与定时器。

需要 rootful Docker、Compose v2 和 devtmpfs。将部署仓库放到 root 管理的 `/opt/zkxs`。从该目录运行。已有旧版实例时，在约定的切换窗口停用旧 `zkxs-robot-core-serial.timer` 和 `zkxs-robot-core-usb-camera.timer`，再沿用原 Compose 项目名切换。首次加载 host 网络及设备目录会重建 `robot_core` 一次，之后 USB 插拔仅更新设备目录。

部署配置可放在 root 管理的 `/etc/zkxs/robot-core.env`。默认值如下，数字组可用宿主的 `getent group dialout video plugdev` 核对。

```ini
ROBOT_COMPOSE_PROJECT=zkxs
ROBOT_USB_DEV_DIR=/dev/zkxs-robot-core-dev
ROBOT_USB_SERIAL_GID=20
ROBOT_USB_VIDEO_GID=44
ROBOT_USB_USER_GID=46
ROS_DOMAIN_ID=42
```

```bash
docker compose --project-directory . -f docker/robot_core/compose.yaml build
sudo install -m 0644 docker/robot_core/deploy/zkxs-robot-core{.service,-usb.service,-usb.timer} /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now zkxs-robot-core.service
sudo journalctl -u zkxs-robot-core-usb.service -n 20
docker compose -p zkxs --project-directory . -f docker/robot_core/compose.yaml exec robot_core bash
```

启动服务会在拉起容器前生成设备目录，并启动刷新定时器。仅在手动管理时，可单独启动 `zkxs-robot-core-usb.service` 和 `zkxs-robot-core-usb.timer`，再运行 Compose。独立验证需使用独立的 Compose 项目和 `ROBOT_USB_DEV_DIR`，例如 `/dev/zkxs-robot-core-dev-check`。同一 host 网络会共用监听端口，测试端口应单独选取。

如 NX 无法直达 Docker Hub，可在构建前设置已经验证的 Jazzy ARM64 基础镜像来源。Ubuntu Noble ARM64 和 ROS Noble 官方 apt 源已在该 NX 验证。

```bash
export ROS_BASE_IMAGE=docker.m.daocloud.io/library/ros:jazzy-ros-base-noble@sha256:00b8d47a6e6384a2834e3d01fa87ae767876543baa574f2d64a75c04ea33c698
```

## 与 vision 联调

两个目录位于同一工作树且相关镜像准备好后，使用两个默认的 host 配置。两个容器使用相同的 `ROS_DOMAIN_ID` 和 Fast DDS UDPv4，通过 NX 网络命名空间发现 ROS 2 节点。

```bash
docker compose --project-directory . -p zkxs \
  -f docker/robot_core/compose.yaml \
  -f docker/vision/compose.yaml up -d
```

## NX 实测

L4T 36.4.3、Docker 27.5.1、Compose 2.32.4。复用在 NX 构建的 Jazzy ARM64 镜像。独立容器 `a9f7e233fe0627a4e3a7a78c9360d82c95ee9db7ec8a3f84d6640eda4c6e2e41` 的启动时间为 `2026-11-19T18:26:34.514086369Z`。宿主和容器共享相同网络命名空间及网卡列表。宿主通过回环地址直接访问容器监听端口。容器交互 PTY 和可写的私有 `/dev/shm` 可用。与 `vision` 的 host 覆盖合并通过 NX 原生 Compose 校验。

| 验证 | 结果 |
| --- | --- |
| Gemini 345Lg 拔出前 | 非 root 进程用宿主同名的 `/dev/video0` 读取 3 帧 `640×480 Z16 @ 15 fps`，并从 `/dev/bus/usb/001/010` 读取 18 字节 USB 描述符。 |
| 物理拔出，18:28:26 UTC | 宿主不再枚举相机，容器内原 V4L2 节点和 USB 总线节点均消失。 |
| 物理插回，18:29:13 UTC | 容器用宿主当前的 `/dev/video0` 和新的 `/dev/bus/usb/001/011` 恢复深度取帧与描述符读取。3 帧均含有效深度。 |

各阶段容器 ID 和启动时间一致。NX 当时没有枚举出 `ttyUSB*` 或 `ttyACM*`，因此多串口并行、串口读写和 `/dev/robot-base` 的实物测试待有设备时完成。相机验证覆盖重新打开节点，长期运行的 ROS 2 相机驱动及需 USB 总线写权限的 SDK 需分别验证。

### zkxs-001 的 D6、Airy 和传感器 TF

D6 底盘默认读取 [track_sdk 包内配置](../../model/drivers/track_sdk/config/track_sdk.yaml)，通过 USB 序列号绑定本车的 C 板。从旧部署迁移时，在环境文件中清空 `ZKXS_TRACK_CONFIG` 或移除旧定义，让整车入口使用包内配置。

```dotenv
ZKXS_SENSOR_KIT_ENABLED=true
ZKXS_ORBBEC_ENABLED=false
```

整车通过 [lidar.launch.py](../../model/launch/track_launch/robot_core/launch/devices/lidar.launch.py) 启动 Airy，默认加载 [config/devices/airy.yaml](../../model/launch/track_launch/robot_core/config/devices/airy.yaml)。单独测试时运行 `ros2 launch track_launch lidar.launch.py`。Airy 向 NX 雷达口的 `192.168.1.102` 发送 UDP。

从旧部署迁移时，删除环境文件中的 `ZKXS_AIRY_CONFIG` 定义即可使用包内配置。整车仍支持用绝对路径指定其他雷达 YAML，显式设置 `ZKXS_AIRY_CONFIG=` 则跳过雷达。

整车默认从 [config/function/date_adapter.yaml](../../model/launch/track_launch/robot_core/config/function/date_adapter.yaml) 加载 Airy IMU 参数。运行 `ros2 param get /airy_imu_adapter calibration.linear_acceleration_scale` 应读到 `9.80665`。当前驱动输出的加速度以 g 表示，静置时校正话题的加速度模长应接近 9.81 m/s²。

D6 以 22 mm 主动轮半径和 200 mm 履带中心距计算里程计，尺寸待地面标定。独立车身急停适用性保留为未知。用 `ros2 topic echo /control/drive_safety --once` 查看各反馈有效位。

`track_sensor_kit` 的三个固定关节直接定义在 [track_sensor_kit.urdf](../../model/vehicle/track_sensor_kit/urdf/track_sensor_kit.urdf) 中，父坐标系均为 `base_link`。用 `ros2 run tf2_ros tf2_echo base_link rslidar` 核对雷达变换。IMU 和相机坐标分别为 `imu_link` 和 `camera_link`。验收外参需要实测安装位置和朝向，预留的相机坐标系可以在相机未安装时发布。
