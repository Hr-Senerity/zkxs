# zkxs

履带机器人 V2 车端仓库，包含 ROS 2 Jazzy 的 Core、Vision 和 Jetson 部署工具。STM32 固件由底盘团队单独交付，部署前核对串口协议和车型。

```text
zkxs/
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

`main` 为集成和双容器部署分支。单独开发或部署某个角色时，按 [dev/robot_core 的说明](https://github.com/Hr-Senerity/zkxs/blob/dev/robot_core/README.md) 或 [dev/vision 的说明](https://github.com/Hr-Senerity/zkxs/blob/dev/vision/README.md) 操作。

车端网关提供本车配对、地图、位姿、状态、媒体和任务接口，各车独立执行导航和底盘控制。车队任务到达网关时，仍由网关核对车队上下文、本车地图绑定、控制租约及安全门控。网关接收有权限的写端发布的会话镜像，并向获授权终端提供只读视图。车队协调器的源码、协议、回归及构建入口已迁至 `zkxs-app/tools/fleet_coordinator/`。Windows App 构建时打包本机协调器，跨终端共享车队时也从 App 仓构建独立 HTTPS 协调服务。 [协调器源码与部署](https://github.com/Hr-Senerity/zkxs-app/tree/dev/computer/tools/fleet_coordinator)

## ROS 2 开发构建

Orbbec 和 MOLA 源码随仓库检出。Core 开发构建前，在宿主机仓库根目录执行 `git submodule update --init --recursive -- model/planning/navigation2`。正式部署脚本自动完成这一步。在各自已挂载源码的开发容器里，从 `/workspace/zkxs` 运行对应的一条命令。

```bash
bash scripts/build-workspace.sh robot_core
bash scripts/build-workspace.sh vision
```

Core 和 Vision 分别使用 `docker/<角色>/colcon-defaults.yaml`，各自写入 `build/<角色>`、`install/<角色>` 和 `log/<角色>`。Core 包含驱动、定位、导航、网关、Task 和仲裁器。Vision 构建视觉节点、共享帧和所需接口。两者通过 `zkxs_vehicle_selection` 选择同一个车型包。

## Jetson 双容器部署

### 部署前检查

在 Jetson Orin NX 上安装 Docker Engine、Docker Compose 插件和 NVIDIA Container Toolkit。以普通部署用户检出仓库，在检出目录运行只读预检。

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

预检显示配置文件和将采用的用户、车号、网关地址与端口，并检查 Jetson 平台、容器运行时、磁盘、端口和子模块状态。缺失或未对齐的子模块由正式部署准备。R36／Ubuntu 22.04 是已验证的宿主基线。使用自动发现时，宿主需要 Avahi 和 Python D-Bus 模块。 宿主机还需 `python3-yaml`，网关首次编译需能访问 Cargo 锁定的依赖或已配置的离线源。

### 配置单局域网

Windows App 和 Jetson 接入同一局域网即可。部署脚本将自身所在的 Git 检出根目录设为 `ZKXS_WORKTREE`，Core 和 Vision 共用这份源码，各自使用本角色的 `colcon-defaults.yaml`、`build`、`install` 和 `log` 子目录。

用户可编辑的配置在 [docker/zkxs.env](docker/zkxs.env)。默认用户为 `nvidia`，车号为 `zkxs-001`，网关自动选址，HTTPS 端口为 `8443`。部署用户不同或部署多辆车时，分别填写实际用户和唯一车号。正式部署会生成 `/etc/zkxs/robot-core.env` 供宿主服务读取。

默认车型为 `ZKXS_VEHICLE_TYPE=track`。启动策略、节点参数及许可分开维护，详见 [Track 入口](model/launch/track_launch/README.md)。打开 `docker/zkxs.env` 时，请以所检出的版本为准。

| 配置位置 | 用途 |
| --- | --- |
| [startup.yaml](model/launch/track_launch/robot_core/config/startup.yaml) | 默认仅 Sensor Kit 自动启动。底盘、雷达、相机手动启动。 |
| [devices](model/launch/track_launch/robot_core/config/devices) | 核对串口、Airy 网络、相机序列号和对齐方式。雷达专用网口通过 `ZKXS_AIRY_HOST_INTERFACE` 指定，留空保持现有网络。 |
| [business.yaml](model/launch/track_launch/robot_core/config/function/business.yaml) | 配置 Gateway、Task、仲裁器及共用开关。 |
| [capabilities.yaml](model/launch/track_launch/vision/config/capabilities.yaml) | 设置车型允许的视觉 ID。App 以网关实际返回的可用列表为准。 |

若当前检出包含 `model/common/zkxs_device_launch/config/hardware.yaml`，还应核对两个角色的 `ZKXS_LIDAR_MODEL`、`ZKXS_IMU_MODEL`、`ZKXS_CAMERA_MODEL`、`ZKXS_COMPUTE_MODEL`。Track 默认是 `rs_airy`、`rs_airy`、`orbbec_gemini_345lg`、`orin_nx`。这一版同时检查主控视觉许可和相机输入。缺少该硬件表的版本只按自身车型配置部署。

默认 `auto` 同时监听本机回环和符合条件的物理有线／无线接口 IPv4。可用 `ZKXS_GATEWAY_INTERFACES` 限定接口。运行中网关随接口地址变化更新监听，发现服务按实际可用地址公告或撤回。需要固定监听时，可把 `ZKXS_GATEWAY_ADDRESSES` 改成逗号分隔的实际宿主 IPv4。`127.0.0.1` 只用于 Jetson 本机验证。修改配置后，停稳并释放租约，再运行 `deploy.sh` 和 `start.sh` 应用配置。保留原车号和身份目录可沿用原配对。

部署用户的 `~/connect/<vehicle_id>/` 保留该车证书、私钥、授权库与 `配对码.txt`。首次可提前放入同目录下仅本人可读的 `预设配对码.txt`。重复部署沿用已有值，构建输出不会显示配对码。手动配置过旧身份目录时设置 `ZKXS_GATEWAY_LEGACY_DIR`。迁移前停止旧网关写入，部署会拒绝复制仍在使用的旧库。

### 安装与更新

首次在 Jetson 上检出所需分支或发布标签。进入检出目录运行预检，按提示修改配置，或者直接使用默认值。正式部署会以配置的部署用户初始化子模块及其嵌套依赖，并构建缺失的镜像。

```bash
git clone --branch main --single-branch https://github.com/Hr-Senerity/zkxs.git ~/zkxs
cd ~/zkxs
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
sudo bash scripts/start.sh --reload all
```

部署脚本从 Jetson 宿主机运行，准备阶段保存旧配置和镜像回退标签到 `/var/backups/zkxs/`，由容器构建各自工作区。仅更新复用运行容器。常规 `start.sh` 重复调用保持同一批进程，源码更新后显式 `--reload` 才重启选定服务。运行入口仍由 `zkxs.service` 管理开机自启。回退时按备份的 `images.txt` 恢复旧镜像标签，恢复 `runtime.tar` 中的配置，使用旧源码及对应构建产物再启动。

日常启停用 `sudo systemctl start zkxs.service` 和 `sudo systemctl stop zkxs.service`。单元依赖 Docker 和现有 USB 投影服务，启动先 core 后 vision，停止顺序相反。正式部署有身份时，Core 启动网关、Task、速度仲裁器和自动设备，Vision 节点常驻待命。手动设备需另起车型入口。MOLA、二维栅格和 Nav2 由 Task 按需启动，不要重复拉起。Docker 对非零退出最多重启三次。用 `journalctl -b -u zkxs.service`、`docker inspect` 和 `docker logs` 检查单元、容器重启计数和 launch 状态。两服务继续共享宿主网络和 Fast DDS 配置。 [独立启动命令](model/launch/track_launch/README.md)

### 启动后连接 App

1. 在 Jetson 桌面打开「车辆连接管理」并查看配对码。该菜单也提供换码和终端丢失处理。部署时检测到 Zenity 即安装图形菜单。未安装时，桌面入口打开终端菜单，也可运行 `bash /opt/zkxs/scripts/connect.sh --user nvidia --vehicle zkxs-001 desktop`。
2. 在 Windows App 的「车辆管理」选择发现的车辆并输入配对码。Avahi 已安装时，宿主发现服务广播车辆 ID、API 和显示名。搜索不到时可手填网关的 HTTPS 地址。新配对默认只读。需要控制时，在 Jetson 选择「允许此终端操控」，再由 App 取得该车控制租约。
3. 单台 Windows 可用 App 自带的本机协调器，配对车辆后即可使用总览和编队组控。多台 Windows 要共享同一车队时，在现有局域网另行部署一套 HTTPS 协调服务，由管理员预置只读端和唯一写端的信任信息。 [共享协调服务部署](https://github.com/Hr-Senerity/zkxs-app/blob/dev/computer/tools/fleet_coordinator/README.md)

在「车辆连接管理」选择「刷新配对码」可换码，已登记终端保持配对。车辆停稳并释放控制租约后，部署用户可用 `bash /opt/zkxs/scripts/connect.sh --user nvidia --vehicle zkxs-001 observe <terminal-id>` 将指定终端改为只读，保留现有配对。终端通过既有会话刷新读取权限。再次授予操控使用 `allow <terminal-id>`。

### 部署文件导航

| 用途 | 从哪里进入 |
| --- | --- |
| Orin NX 安装、更新和构建镜像 | 宿主从 core 检出运行 [scripts/deploy.sh](scripts/deploy.sh)。`--check` 调用 [preflight_deploy.py](scripts/preflight_deploy.py) 做共用预检。安装准备运行文件及 systemd 单元，并在对应容器中调用 [build-workspace.sh](scripts/build-workspace.sh) 构建各自安装目录。 |
| 日常启停与配对 | [scripts/start.sh](scripts/start.sh) 启动 [zkxs.service](docker/zkxs.service) 并对齐 Compose，`--reload` 显式重启选定角色。停机用 `systemctl stop zkxs.service`。桌面「车辆连接管理」或已安装的 [connect.sh](scripts/connect.sh) 访问 [connect_identity.py](scripts/connect_identity.py)，使用部署用户的本车身份与授权库。 |
| 内部运行链 | `zkxs.service` 调用已安装的 [docker/deploy.sh](docker/deploy.sh)，合并两个角色的 `compose.yaml` 和 [compose.deploy.yaml](docker/compose.deploy.yaml)。容器内 [run-launch.sh](docker/run-launch.sh) 加载 Jazzy 和本角色安装目录，再启动 `track_launch`。发现及 NX 指标分别由 [zkxs-discovery.service](docker/zkxs-discovery.service) 和 [zkxs-nx-resources.service](docker/zkxs-nx-resources.service) 管理。 |
| 开发与编译 | 使用各角色的 Dockerfile、Compose 开发覆盖与 colcon 模板。MOLA 随 Core 一次编译。[Core 开发](docker/robot_core/README.md#jetson-开发容器) · [Vision 开发](docker/vision/README.md) |
| 宿主设备设置 | 联合部署安装 USB 投影服务和设备授权规则。在 `devices/track_sdk.yaml` 设置 `serial_device`，在 `devices/orbbec.yaml` 设置 `serial_number`。[设备范围与权限](docker/robot_core/README.md#usb-设备) |

## 分支合并

根 `README.md` 随分支独立维护。合入开发代码时，在接收分支运行 `bash scripts/merge-code.sh dev/robot_core` 或 `bash scripts/merge-code.sh dev/vision`。脚本保留接收分支的根 README，其他冲突处理后再执行 `git commit`。
