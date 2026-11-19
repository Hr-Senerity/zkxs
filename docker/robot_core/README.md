# robot_core 容器环境

Jetson Orin NX 的 `linux/arm64`、Ubuntu 24.04、ROS 2 Jazzy 环境。镜像按包安装 Nav2 定位、规划和控制组件，以及 SLAM Toolbox、`robot_localization`、Fast DDS 和串口相关依赖。Nav2 软件包范围避开 `nav2_bringup` 所带的 Gazebo 仿真依赖。底盘、雷达、相机的项目驱动与设备 SDK 接入，以及导航和网关启动入口留待对应模块实现。

从仓库根目录执行，要求 Docker Engine 和 Compose v2.24.4 或更新版本。

```bash
docker compose --project-directory . -f docker/robot_core/compose.yaml config --quiet
docker compose --project-directory . -f docker/robot_core/compose.yaml build
docker compose --project-directory . -f docker/robot_core/compose.yaml run --rm robot_core bash
```

Compose 默认运行一个等待进程，`run` 命令末尾加 `bash` 可进入 Jazzy 环境。默认服务使用 `runc`，以 UID/GID `1000:1000` 非特权运行。它和 `vision` 使用 Fast DDS UDP，默认 ROS 域为 `42`。

## 现场默认配置

`compose.yaml` 自带内部 `robot_ros`、传感器网和调度入口。先按现场网口或 VLAN 预建传感器 Docker 网络，默认名为 `zkxs_sensors`，可通过 `ROBOT_SENSOR_NETWORK` 指定已存在的网络。传感器需要固定 UDP 目的地址时，再将 `ROBOT_SENSOR_IP` 设为已确认的容器地址。管理入口默认绑定 `127.0.0.1:8080`。需接入 Android 或 PC 时设置 `ROBOT_LAN_BIND_IP` 为已核对的 NX 管理网地址，`ROBOT_GATEWAY_PORT` 可配置宿主端口。当前只预留映射，网关应用尚未开发。

现场 Fast DDS 只使用 `robot_ros` 的 `172.30.108.2`。其他容器从 `172.30.108.128/25` 动态取址。若内部子网冲突，同时修改 Compose 的子网、动态地址池、容器地址和 `fastdds-field.xml` 的地址。工程局域网调试时，显式叠加 `-f docker/robot_core/compose.host.yaml`，该配置取消现场端口映射和 DDS 网卡限制。开发电脑上的 RViz2 使用同一 ROS 域。Docker 27 的回环端口绑定仍须结合管理 VLAN 或宿主防火墙限制同一二层网络的访问，部署实际网关服务前应复核。 [Docker 端口发布说明](https://docs.docker.com/engine/network/port-publishing/)

## STM32 自动接入

现场通过 `deploy/zkxs-robot-core-serial.timer` 启动和维护 `robot_core`。底盘可缺席，Compose 会读取无设备配置并启动容器。将已确认的唯一设备链接填写为 `ROBOT_STM32_BY_ID=/dev/serial/by-id/<设备标识>`。定时服务发现该链接指向存在的 `ttyACM` 或 `ttyUSB` 字符设备时，读取设备组并生成单设备读写映射，容器内路径为 `/dev/robot-base`。拔出和重新插入时会重新计算设备身份并重建 `robot_core`。检查周期约 2 秒，另需容器重启时间。若硬件不提供可区分的 `by-id`，现场应先建立并验证唯一的 udev 链接。

重建会同时中断 `robot_core` 内的 IO、导航和调度网关。`vision` 不随之重启。串口授权作用于 `robot_core`，容器内按进程隔离需要另配进程账号和设备组。定时服务无需日常手工叠加串口配置。

现场安装时把经过审阅、由 root 管理的部署目录放到 `/opt/zkxs`。先构建镜像并建好传感器网，再将设备与网络参数写入 root 管理的 `/etc/zkxs/robot-core.env`，最后安装并启用定时服务。

```bash
sudo install -m 0644 docker/robot_core/deploy/zkxs-robot-core-serial.{service,timer} /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now zkxs-robot-core-serial.timer
sudo journalctl -u zkxs-robot-core-serial.service -n 20
```

现场启停由定时服务管理。维护时先停用 timer，再停止或重建容器。切到工程 host 网络可设置 `ROBOT_CORE_NETWORK_MODE=host`，并为 `vision` 使用对应的 host 调试配置。

## USB 深度相机热插拔

在 NX 上，实测 USB 相机是 Orbbec Gemini 345Lg（`2bc5:0813`）。UVC 的接口 `00`、V4L2 索引 `0` 输出 `Z16` 深度。独立相机定时器每约 1 秒按 VID/PID、序列号、接口和索引识别设备，只在专用目录投影一个 `/dev/zkxs-usb-camera/depth` 字符设备。它不调用 Docker 或 STM32 协调脚本。设备拔出时节点消失，重插后可在同一路径重新打开，容器保持运行。使用长期打开设备的业务驱动时，由驱动自行关闭失效句柄和重连。

将以下值写入 root 管理的 `/etc/zkxs/robot-core.env`。使用宿主实际的相机序列号和设备组。默认投影目录是 `/dev/zkxs-usb-camera`，独立测试可用 `ROBOT_USB_CAMERA_DIR` 指定同前缀的专用目录，例如 `/dev/zkxs-usb-camera-check`。

```ini
ROBOT_USB_CAMERA_ENABLED=1
ROBOT_USB_CAMERA_ID=2bc5:0813
ROBOT_USB_CAMERA_SERIAL=<实际序列号>
ROBOT_USB_CAMERA_INTERFACE=00
ROBOT_USB_CAMERA_VIDEO_INDEX=0
ROBOT_USB_CAMERA_GID=<宿主深度节点的数字组ID>
```

构建带 `v4l2-ctl` 的镜像，再安装相机单元并先运行一次投影服务。启用相机选项后，现有 `robot_core` 需要一次计划内重建，以加载设备规则和挂载。使用 STM32 定时器管理时会自动加载 `compose.usb-camera.yaml`。手动启动时显式叠加该文件，仍沿用现场默认网络。

```bash
sudo install -m 0644 docker/robot_core/deploy/zkxs-robot-core-usb-camera.{service,timer} /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl start zkxs-robot-core-usb-camera.service
sudo systemctl enable --now zkxs-robot-core-usb-camera.timer
```

相机模式保持非 root、非特权，不挂载整个 `/dev` 或 `/dev/bus/usb`。专用目录只读挂载，主设备号 81 的 cgroup 规则放行 V4L2 动态次设备号的读写，投影目录只包含选中的深度设备。该配置当前供直接打开深度节点的工具或驱动使用。临时诊断可运行 `v4l2-ctl -d /dev/zkxs-usb-camera/depth --list-formats-ext`。

NX 验证使用固定摘要的 Jazzy ARM64 基础镜像。构建前在 NX 验证了 Noble 源并下载 `v4l-utils 1.26.1-4build3` ARM64 包。独立容器 `abb5e07a12bd05684eb10b679b026248f5f06f9f51476bfbc8e0beea6c3a7bc6` 的启动时间为 `2026-11-19T17:34:50.988296613Z`。先在投影目录为空时启动容器，再启动投影服务。容器 ID 与启动时间保持一致，非 root 进程成功获取 3 帧 `640×480 Z16` 深度，帧率 15 fps，合计 1,843,200 字节，每帧均含有效深度样本。

完整物理拔插使用独立容器 `031b7eff70643181e06f633453f063ce40fc5f243ed1052957d94008799414ac`，启动时间为 `2026-11-19T18:10:14.360694894Z`。该容器以 UID/GID `1000:1000` 运行，专用设备目录只读挂载。以下为 NX 观测到状态的 UTC 时间。

| 时间 | 宿主与容器观测 |
| --- | --- |
| 18:11:10 | 宿主识别到相机，容器首次打开深度节点并读到 3 帧 `640×480 Z16 @ 15 fps`。 |
| 18:11:48 | 实际拔掉 USB 线后，宿主上的 USB 设备和容器内的深度节点均消失。 |
| 18:12:28 | 插回同一接口后，节点重新出现，容器重新打开并读到 3 帧同规格深度，共 1,843,200 字节，每帧均含有效样本。 |

三步的容器 ID 和启动时间一致。取帧使用 `v4l2-ctl` 每次重新打开设备，长期运行的 ROS 2 相机驱动重连需单独验证。

## 与 vision 合用

两个分支的文件都进入同一工作树后，从仓库根目录执行。

```bash
docker compose --project-directory . -p zkxs \
  -f docker/robot_core/compose.yaml -f docker/vision/compose.yaml config --quiet
docker compose --project-directory . -p zkxs \
  -f docker/robot_core/compose.yaml -f docker/vision/compose.yaml build
```

两服务共用项目内的 `robot_ros`。进行工程局域网联调时，两边都加载各自的 `compose.host.yaml`。NX 的 Docker 安装版本需核对 L4T 36.4.3 的兼容性。

## 目标机源检查

NX 的 Docker Hub 认证请求超时且 Registry 连接被拒。已从 NX 经 DaoCloud 核对 Jazzy ROS 基础镜像的索引摘要及 ARM64 manifest。需要使用此来源时，在构建前设置 `ROS_BASE_IMAGE`。

```bash
export ROS_BASE_IMAGE=docker.m.daocloud.io/library/ros:jazzy-ros-base-noble@sha256:00b8d47a6e6384a2834e3d01fa87ae767876543baa574f2d64a75c04ea33c698
```

Ubuntu Noble ARM64 源和 ROS Noble 官方源在 NX 上均可访问。已在 NX 完整拉取固定摘要的 Jazzy ARM64 基础镜像。Docker Engine 27.5.1、Compose 2.32.4、Buildx 0.20.0 和 NVIDIA Container Toolkit 1.20.2 已在 L4T 36.4.3 上安装。宿主 BSP 和 Humble 保持原版本。独立、双容器合并、现场和 host 调试 Compose 均通过 NX 原生校验。

## NX 运行验证

NX 实际构建并运行了 `linux/arm64` 镜像。Jazzy、Nav2 Controller、`robot_localization` 和 ROS 2 CLI 均可用。通过临时传感器 bridge 验证了三网络接入和仅发布指定的回环管理端口。先启动 `vision` 时实际分配 `172.30.108.129`，随后 `robot_core` 获得固定的 `172.30.108.2`。

现场协调脚本通过 systemd 单元语法校验。在无 STM32 时，实测容器可启动、无设备映射、拒绝非法设备路径、相同状态复查保持同一容器，强制过期的状态会触发 `robot_core` 重建。NX 未枚举出可识别的 STM32 USB 串口，真实插入、拔出、再插入及传感器物理网未验证。该次验证未启用长期运行的 systemd 定时器。
