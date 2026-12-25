# Aether OS

Aether 车端仓库，包含 ROS 2 Jazzy 的 Core、Vision 和 Jetson 部署工具。Track 使用独立交付的 STM32 串口 V2 固件，RANGER MINI 3.0 使用 SocketCAN。

```text
Aether_OS/
├─ scripts/         Jetson 部署、启停和车辆连接入口
├─ docker/          镜像、Compose、systemd 和宿主 USB 配置
├─ config/fastdds/  共享 DDS 配置
└─ model/
   ├─ drivers/       设备驱动
   ├─ common/        公共类型与工具
   ├─ control/       底盘控制
   ├─ localization/ 定位
   ├─ connect/       车端网关、Task 和配对工具
   ├─ vehicle/       传感器安装外参
   ├─ utils/         点云和 IMU 处理
   ├─ vision/        视觉算法与控制
   ├─ planning/      规划
   └─ launch/        启动编排
```

`main` 为集成和双容器部署分支。单独开发或部署某个角色时，按 [dev/robot_core 的说明](https://github.com/Hr-Senerity/Aether_OS/blob/dev/robot_core/README.md) 或 [dev/vision 的说明](https://github.com/Hr-Senerity/Aether_OS/blob/dev/vision/README.md) 操作。

车端网关提供本车配对、地图、位姿、状态、媒体和任务接口，各车独立执行导航和底盘控制。车队任务到达网关时，仍由网关核对车队上下文、本车地图绑定、控制租约及安全门控。网关接收有权限的写端发布的会话镜像，并向获授权终端提供只读视图。车队协调器的源码、协议、回归及构建入口已迁至 `Aether_Pilot/tools/fleet_coordinator/`。Windows Aether Pilot 构建时打包本机协调器，跨终端共享车队时也从 App 仓构建独立 HTTPS 协调服务。 [协调器源码与部署](https://github.com/Hr-Senerity/Aether_Pilot/tree/dev/computer/tools/fleet_coordinator)

## ROS 2 开发构建

Orbbec 和 MOLA 源码随仓库检出。Core 开发构建前，在宿主机仓库根目录执行 `git submodule update --init --recursive -- model/planning/navigation2`。正式部署脚本自动完成这一步。在各自已挂载源码的开发容器里，从 `/workspace/aether` 运行对应的一条命令。

```bash
bash scripts/build-workspace.sh robot_core
bash scripts/build-workspace.sh vision
```

Core 和 Vision 分别使用 `docker/<角色>/colcon-defaults.yaml`，各自写入 `build/<角色>`、`install/<角色>` 和 `log/<角色>`。Core 包含驱动、定位、导航、网关、Task 和仲裁器。Vision 构建视觉节点、共享帧和所需接口。两者通过 `aether_vehicle_selection` 选择同一个车型包。

## 从旧版切换

1. 先在旧终端核对车辆停稳、无活动任务、无控制租约。停止 Foxglove，关闭旧版连接管理。在旧检出执行 `sudo bash scripts/start.sh --stop`。查明独立开发容器、旧 USB 和采样服务的归属，再停用原 `zkxs.service` 的开机启动及旧发现、资源采样和 USB 定时器。确认没有旧服务继续占用设备、网口、网关端口或部署锁。不要删除锁文件或直接强停业务。确认旧版退出后，将旧版专用的 `/etc/udev/rules.d/99-zkxs-usb.rules` 备份到规则目录外并停用，防止它覆盖新配置。回退前先撤下新规则并恢复原规则。
2. 使用独立 Linux 检出 `~/Aether_OS` 和空的双角色编译、安装目录。按原车逐项填写 `docker/aether.env`，保留车号、部署用户、端口、专口、车型、证书、地图与历史数据。保留 `/home/<用户>/connect/<车号>`，妥善备份并核对工作区的地图和任务账本。旧收据仅供追溯，禁止把旧安装改名复用。首次必须完整部署。旧环境冲突时先排除占用，切勿同时启动两套。
3. 原 `zkxs-lidar` 或 `zkxs-airy` 仅在受管 UUID、网口和配置相符时原位更名为 `aether-lidar`。核对预检报告，勿更改业务网。部署后核对两容器、`aether-discovery.service`、`aether-nx-resources.service` 与 `aether-robot-core-usb.timer`。Aether Pilot 用 `_aether-robot._tcp` 搜索或手填原地址，V1 默认 HTTPS 端口仍为 8443。
4. 需要回退时，先按同样的停稳、无任务、释租要求停止新版本，停用新服务及定时器，核清原工作树、网络连接名和数据备份，再恢复旧版。旧版无法识别新连接名时，先按原记录复核并恢复受管连接名和 UUID。

## Jetson 双容器部署

### 部署前检查

在 Jetson Orin NX 上安装 Docker Engine、Docker Compose 插件和 NVIDIA Container Toolkit。以普通部署用户检出仓库。按下面的配置说明填写 `docker/aether.env`，尤其要填写实际雷达专口，再在检出目录运行只读预检。

```bash
sudo bash scripts/deploy.sh --check
```

手动排查时可用这些只读命令核对宿主。

```bash
uname -m
test -r /etc/nv_tegra_release && head -n 1 /etc/nv_tegra_release
sudo docker compose version
sudo docker info --format '{{json .Runtimes}}'
ip -br -4 addr show up
sudo ss -ltn
```

预检显示配置文件和将采用的用户、车号、网关地址与端口，并检查 Jetson 平台、容器运行时、磁盘、端口和子模块状态。缺失或未对齐的子模块由正式部署准备。R36／Ubuntu 22.04 是已验证的宿主基线。使用自动发现时，宿主需要 Avahi 和 Python D-Bus 模块。宿主机还需 `python3-yaml`，网关首次编译需能访问 Cargo 锁定的依赖或已配置的离线源。

### 配置单局域网

Windows Aether Pilot 和 Jetson 接入同一局域网即可。部署脚本将自身所在的 Git 检出根目录设为 `AETHER_WORKTREE`，Core 和 Vision 共用这份源码，各自使用本角色的 `colcon-defaults.yaml`、`build`、`install` 和 `log` 子目录。

车辆部署配置在 [docker/aether.env](docker/aether.env)。默认用户为 `nvidia`，车号为 `aether-001`，网关自动选址，HTTPS 端口为 `8443`。部署用户不同或部署多辆车时，分别填写实际用户和唯一车号。正式部署会生成 `/etc/aether/robot-core.env` 供宿主服务读取。

默认车型为 `AETHER_VEHICLE_TYPE=track`。启动策略、节点参数及许可分开维护，详见 [Track 入口](model/launch/track_launch/README.md)。打开 `docker/aether.env` 时，请以所检出的版本为准。

| 配置位置 | 用途 |
| --- | --- |
| [startup.yaml](model/launch/track_launch/robot_core/config/startup.yaml) | 默认仅 Sensor Kit 自动启动。底盘、雷达、相机手动启动。 |
| [devices](model/launch/track_launch/robot_core/config/devices) | 核对串口、雷达网络、相机序列号和对齐方式。Airy 和 MID-360S 均须在 `docker/aether.env` 中手填 `AETHER_LIDAR_HOST_INTERFACE`。 |
| [business.yaml](model/launch/track_launch/robot_core/config/function/business.yaml) | 配置 Gateway、Task、仲裁器及共用开关。 |
| [capabilities.yaml](model/launch/track_launch/vision/config/capabilities.yaml) | 设置车型允许的视觉 ID。App 以网关实际返回的可用列表为准。 |

[公共硬件表](model/common/aether_device_launch/config/hardware.yaml)定义车型、设备组合和主控后端。两个角色共用 `AETHER_VEHICLE_TYPE`、`AETHER_LIDAR_MODEL`、`AETHER_IMU_MODEL`、`AETHER_CAMERA_MODEL` 和 `AETHER_COMPUTE_MODEL`。视觉许可还取决于主控能力及实际输入。

- Track 默认使用 `track`、`rs_airy`、`rs_airy`、`orbbec_gemini_345lg`、`orin_nx`。串口匹配码为 `0x5A4B0001`。改装 MID-360S 时，雷达和 IMU 同时选择 `livox_mid360s`。雷达专口使用 `192.168.1.50/24`，不能与业务网重叠。更换雷达后核实 Sensor Kit 安装外参。
- [RANGER MINI 3.0](model/launch/ranger_mini_launch/README.md) 选 `ranger_mini`。雷达和 IMU 均用 `rs_airy`，相机型号保留默认值，车型启动策略禁用相机。底盘默认使用只读 `can1`，此配置下禁止 CAN 发送，Nav2 与整组业务无法启动。实际运动模式由 SDK 上报。

默认 `auto` 同时监听本机回环和符合条件的物理有线／无线接口 IPv4。可用 `AETHER_GATEWAY_INTERFACES` 限定接口。运行中网关随接口地址变化更新监听，发现服务按实际可用地址公告或撤回。需要固定监听时，可把 `AETHER_GATEWAY_ADDRESSES` 改成逗号分隔的实际宿主 IPv4。`127.0.0.1` 只用于 Jetson 本机验证。修改配置后，停稳并释放租约，再运行 `deploy.sh` 和 `start.sh` 应用配置。保留原车号和身份目录可沿用原配对。

部署用户的 `~/connect/<vehicle_id>/` 保留该车证书、私钥、授权库与 `配对码.txt`。首次可提前放入同目录下仅本人可读的 `预设配对码.txt`。重复部署沿用已有值，构建输出不会显示配对码。手动配置过旧身份目录时设置 `AETHER_GATEWAY_LEGACY_DIR`。迁移前停止旧网关写入，部署会拒绝复制仍在使用的旧库。

### 安装与更新

首次在 Jetson 上检出所需分支或发布标签。进入检出目录，按实机编辑 `docker/aether.env` 后预检。正式部署会以配置的部署用户初始化子模块及其嵌套依赖，并构建缺失的镜像。

```bash
git clone --branch main --single-branch https://github.com/Hr-Senerity/Aether_OS.git ~/Aether_OS
cd ~/Aether_OS
nano docker/aether.env
sudo bash scripts/deploy.sh --check
```

预检通过后安装并启动。

```bash
sudo bash scripts/deploy.sh && sudo bash scripts/start.sh
```

已有旧 core 镜像需要迁移，或 core 镜像定义有改动时，用 `sudo bash scripts/deploy.sh --build-images robot_core` 替代默认安装命令。只构建 vision 用 `--build-images vision`，两者都构建用 `--build-images all`。

维护前先停稳车辆、结束任务并释放租约。修改 ENV、Compose、宿主脚本或首次迁移硬件选型时，请完整部署。仅业务源码变化且两个容器均在使用同一检出及对应镜像时，才使用以下命令。`--update` 沿用已安装的环境。

```bash
sudo bash scripts/deploy.sh --update &&
sudo bash scripts/start.sh
```

完整部署和增量更新都会停止业务。在 Jetson 宿主机执行部署脚本，脚本使用一次性容器构建两个角色并核对同批次收据。成功后运行不带参数的 `sudo bash scripts/start.sh`，按当前配置创建或更新正式容器。部署失败时查看 `/var/lib/aether/deployment.json`，修复后重新完整部署。不要直接改写部署状态或绕过启动检查。

日常启停用 `sudo bash scripts/start.sh` 和 `sudo bash scripts/start.sh --stop`。仅需重启已有容器时可用 `sudo bash scripts/start.sh --reload robot_core`、`--reload vision` 或 `--reload all`。重载沿用原镜像、挂载和环境。单元依赖 Docker 和现有 USB 投影服务，启动先 core 后 vision，停止顺序相反。正式部署有身份时，Core 启动网关、Task、速度仲裁器和自动设备，Vision 节点常驻待命。手动设备需另起车型入口。MOLA、二维栅格和 Nav2 由 Task 按需启动，不要重复拉起。Docker 对非零退出最多重启三次。用 `journalctl -b -u aether.service`、`docker inspect` 和 `docker logs` 检查单元、容器重启计数和 launch 状态。两服务继续共享宿主网络和 Fast DDS 配置。 [独立启动命令](model/launch/track_launch/README.md)

### 启动后连接 App

1. 在 Jetson 桌面打开「车辆连接管理」并查看配对码。该菜单也提供换码和终端丢失处理。部署时检测到 Zenity 即安装图形菜单。未安装时，桌面入口打开终端菜单，也可运行 `bash /opt/aether/scripts/connect.sh --user nvidia --vehicle aether-001 desktop`。
2. 在 Windows Aether Pilot 的「车辆管理」选择发现的车辆并输入配对码。Avahi 已安装时，宿主发现服务广播车辆 ID、API 和显示名。搜索不到时可手填网关的 HTTPS 地址。新配对默认只读。需要控制时，在 Jetson 选择「允许此终端操控」，再由 App 取得该车控制租约。
3. 单台 Windows 可用 App 自带的本机协调器，配对车辆后即可使用总览和编队组控。多台 Windows 要共享同一车队时，在现有局域网另行部署一套 HTTPS 协调服务，由管理员预置只读端和唯一写端的信任信息。 [共享协调服务部署](https://github.com/Hr-Senerity/Aether_Pilot/blob/dev/computer/tools/fleet_coordinator/README.md)

在「车辆连接管理」选择「刷新配对码」可换码，已登记终端保持配对。车辆停稳并释放控制租约后，部署用户可用 `bash /opt/aether/scripts/connect.sh --user nvidia --vehicle aether-001 observe <terminal-id>` 将指定终端改为只读，保留现有配对。[网关](model/connect/aether_vehicle_gateway/README.md#终端权限)通过状态连接心跳刷新本终端权限。再次授予操控使用 `allow <terminal-id>`，终端仍需主动取权。

### 部署文件导航

| 用途 | 从哪里进入 |
| --- | --- |
| Orin NX 安装、更新和构建镜像 | 宿主从仓库根目录运行 [scripts/deploy.sh](scripts/deploy.sh)。`--check` 调用 [preflight_deploy.py](scripts/preflight_deploy.py) 做共用预检。安装准备运行文件及 systemd 单元，并在对应容器中调用 [build-workspace.sh](scripts/build-workspace.sh) 构建各自安装目录。 |
| 日常启停与配对 | [scripts/start.sh](scripts/start.sh) 启动 [aether.service](docker/aether.service) 并对齐 Compose，`--reload` 显式重启选定角色。停机用 `sudo bash scripts/start.sh --stop`。桌面「车辆连接管理」或已安装的 [connect.sh](scripts/connect.sh) 访问 [connect_identity.py](scripts/connect_identity.py)，使用部署用户的本车身份与授权库。 |
| 内部运行链 | `aether.service` 调用已安装的 [scripts/start.sh](scripts/start.sh) 的 `--runtime` 入口。[编排脚本](docker/deploy-compose.sh)合并两个角色的 `compose.yaml` 和 [compose.deploy.yaml](docker/compose.deploy.yaml)，默认 `mixed` 模式再叠加 [compose.dds-shm.yaml](docker/compose.dds-shm.yaml)。容器内 [run-launch.sh](docker/run-launch.sh) 加载 Jazzy 和本角色安装目录，按车型选择 `track_launch` 或 `ranger_mini_launch`。发现及 NX 指标分别由 [aether-discovery.service](docker/aether-discovery.service) 和 [aether-nx-resources.service](docker/aether-nx-resources.service) 管理。 |
| 开发与编译 | 使用各角色的 Dockerfile、Compose 开发覆盖与 colcon 模板。MOLA 随 Core 一次编译。[Core 开发](docker/robot_core/README.md#jetson-开发容器) · [Vision 开发](docker/vision/README.md) |
| 宿主设备设置 | 联合部署安装 USB 投影服务和设备授权规则。在 `devices/track_sdk.yaml` 设置 `serial_device`，在 `devices/orbbec.yaml` 设置 `serial_number`。[设备范围与权限](docker/robot_core/README.md#usb-设备) |

**静态联验范围**　2026-12-25，Orin NX 完成 Core 68 包和 Vision 7 包冷构建及重启复核。随后增量更新车端，Windows Aether Pilot 从 0.0.102 覆盖安装测试版 0.0.103，原配对保留。已验证持租降权、重新授权和空地图提示。底盘、雷达与相机均未启动，未验证运动或媒体链路。

## 分支合并

根 `README.md` 随分支独立维护。跨分支合并时保留接收分支的根 README，解决其余冲突并审核后再提交。
