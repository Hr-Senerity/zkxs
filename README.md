# zkxs

履带机器人 V2 的开发仓库，覆盖 ROS 2 Jazzy 车载软件、STM32 底盘固件和联调配置。

```text
zkxs/
├─ scripts/         Jetson 部署、启停和车辆连接入口
├─ docker/          镜像、Compose、systemd 和宿主 USB 配置
├─ config/fastdds/  共享 DDS 配置
├─ docs/            架构、接口与联调记录
└─ model/
   ├─ drivers/       设备驱动
   ├─ common/        公共类型与工具
   ├─ control/       底盘控制
   ├─ localization/ 定位
   ├─ perception/   感知
   ├─ planning/      规划
   ├─ launch/        启动编排
   ├─ app/           应用入口
   ├─ version/       版本记录
   └─ ai-model/      AI 模型及其说明
```

`main` 为集成和双容器部署分支。单独开发或部署某个角色时，按 [dev/robot_core 的说明](https://github.com/Hr-Senerity/zkxs/blob/dev/robot_core/README.md) 或 [dev/vision 的说明](https://github.com/Hr-Senerity/zkxs/blob/dev/vision/README.md) 操作。

车端网关提供本车配对、地图、位姿、状态、媒体和任务接口，各车独立执行导航和底盘控制。车队任务到达网关时，仍由网关核对车队上下文、本车地图绑定、控制租约及安全门控。网关接收有权限的写端发布的会话镜像，并向获授权终端提供只读视图。车队协调器的源码、协议、回归及构建入口已迁至 `zkxs-app/tools/fleet_coordinator/`。Windows App 构建时打包本机协调器，跨终端共享车队时也从 App 仓构建独立 HTTPS 协调服务。 [协调器源码与部署](https://github.com/Hr-Senerity/zkxs-app/tree/dev/computer/tools/fleet_coordinator)

## ROS 2 开发构建

每个容器的开发构建模板放在自己的 Docker 配置目录。构建 `robot_core` 前先初始化 [Orbbec 源码子模块](docker/robot_core/README.md)。在各自的开发容器中，从仓库根目录运行相应命令：

```bash
COLCON_DEFAULTS_FILE="$PWD/docker/robot_core/colcon-defaults.yaml" colcon build
COLCON_DEFAULTS_FILE="$PWD/docker/vision/colcon-defaults.yaml" colcon build
```

两套模板都从 `model/` 发现 ROS 包。`robot_core` 选择 `track_launch`、本车设备包及 Nav2 实车依赖闭包，`vision` 仅选择 `track_launch`。两套构建目录分别位于 `build/`、`install/` 和 `log/` 下。启动资源分别在 `track_launch/robot_core/` 和 `track_launch/vision/`。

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

预检显示配置文件和将采用的用户、车号、网关地址与端口，并检查 Jetson 平台、容器运行时、磁盘、端口和子模块状态。缺失或未对齐的子模块由正式部署准备。R36／Ubuntu 22.04 是已验证的宿主基线。使用自动发现时，宿主需要 Avahi 和 Python D-Bus 模块。

预检还检查 ROS、Ubuntu 和 Rust 基础镜像的 ARM64 版本。配置的源不可达时，脚本会探测两个 DaoCloud 备用地址，并以黄色 `WARN` 显示可用结果。正式构建使用选中的固定镜像摘要。可在 `docker/zkxs.env` 手动设置 `ROS_BASE_IMAGE`、`UBUNTU_BASE_IMAGE` 或 `RUST_BASE_IMAGE`。

### 配置单局域网

Windows App 和 Jetson 接入同一局域网即可。部署脚本将自身所在的 Git 检出根目录设为 `ZKXS_WORKTREE`，Core 和 Vision 共用这份源码，各自使用本角色的 `colcon-defaults.yaml`、`build`、`install` 和 `log` 子目录。

用户可编辑的配置在 [docker/zkxs.env](docker/zkxs.env)。默认用户为 `nvidia`，车号为 `zkxs-001`，网关自动选址，HTTPS 端口为 `8443`。部署用户不同或部署多辆车时，分别填写实际用户和唯一车号。正式部署会生成 `/etc/zkxs/robot-core.env` 供宿主服务读取。

默认 `auto` 同时监听本机回环和符合条件的物理有线／无线接口 IPv4。可用 `ZKXS_GATEWAY_INTERFACES` 限定接口。运行中网关随接口地址变化更新监听，发现服务按实际可用地址公告或撤回。需要固定监听时，可把 `ZKXS_GATEWAY_ADDRESSES` 改成逗号分隔的实际宿主 IPv4。`127.0.0.1` 只用于 Jetson 本机验证。修改配置后，停稳并释放租约，再运行 `deploy.sh` 和 `start.sh` 应用配置。保留原车号和身份目录可沿用原配对。

部署用户的 `~/connect/<vehicle_id>/` 保留该车证书、私钥、授权库与 `配对码.txt`。首次可提前放入同目录下仅本人可读的 `预设配对码.txt`。重复部署沿用已有值，构建输出不会显示配对码。手动配置过旧身份目录时设置 `ZKXS_GATEWAY_LEGACY_DIR`。迁移前停止旧网关写入，部署会拒绝复制仍在使用的旧库。

### 安装与更新

首次在 Jetson 上检出所需分支或发布标签。进入检出目录运行预检，按提示修改配置，或者直接使用默认值。正式部署会以配置的部署用户初始化子模块及其嵌套依赖，并构建缺失的镜像。

```bash
git clone --branch main --single-branch https://github.com/Hr-Senerity/zkxs.git ~/zkxs
cd ~/zkxs
sudo bash scripts/deploy.sh --check
```

已有 `~/zkxs` 检出时，更新原目录后重新预检。

```bash
cd ~/zkxs
git switch main && git pull --ff-only origin main && sudo bash scripts/deploy.sh --check
```

预检通过后安装并启动。

```bash
sudo bash scripts/deploy.sh && sudo bash scripts/start.sh
```

已有旧 core 镜像需要迁移，或预检提示 core 镜像定义有改动时，用 `sudo bash scripts/deploy.sh --build-images robot_core` 替代默认安装命令。需要重建 vision 时用 `--build-images vision`，两者都重建用 `--build-images all`。等待部署成功后再运行 `sudo bash scripts/start.sh`。

仅更新业务源码时，先更新当前检出，再运行以下命令。`--update` 同步该版本固定的子模块并沿用已安装的配置。

```bash
sudo bash scripts/deploy.sh --update
sudo bash scripts/start.sh --reload all
```

部署脚本从 Jetson 宿主机运行，准备阶段保存旧配置和镜像回退标签到 `/var/backups/zkxs/`，由容器构建各自工作区。仅更新复用运行容器。常规 `start.sh` 重复调用保持同一批进程，源码更新后显式 `--reload` 才重启选定服务。运行入口仍由 `zkxs.service` 管理开机自启。回退时按备份的 `images.txt` 恢复旧镜像标签，恢复 `runtime.tar` 中的配置，使用旧源码及对应构建产物再启动。

日常启停用 `sudo systemctl start zkxs.service` 和 `sudo systemctl stop zkxs.service`。单元依赖 Docker 和现有 USB 投影服务，启动先 core 后 vision，停止顺序相反。两个容器各自由前台 `ros2 launch` 保持待命，设备和功能通过独立入口手动启动。Docker 对非零退出最多重启三次。用 `journalctl -b -u zkxs.service`、`docker inspect` 和 `docker logs` 检查单元、容器重启计数和 launch 状态。两服务继续共享宿主网络和 Fast DDS 配置。 [独立启动命令](model/launch/track_launch/README.md)

### 启动后连接 App

1. 在 Jetson 桌面打开「车辆连接管理」并查看配对码。该菜单也提供换码和终端丢失处理。部署时检测到 Zenity 即安装图形菜单。未安装时，桌面入口打开终端菜单，也可运行 `bash /opt/zkxs/scripts/connect.sh --user nvidia --vehicle zkxs-001 desktop`。
2. 在 Windows App 的「车辆管理」选择发现的车辆并输入配对码。Avahi 已安装时，宿主发现服务广播车辆 ID、API 和显示名。搜索不到时可手填网关的 HTTPS 地址。新配对默认只读。需要控制时，在 Jetson 选择「允许此终端操控」，再由 App 取得该车控制租约。
3. 单台 Windows 可用 App 自带的本机协调器，配对车辆后即可使用总览和编队组控。多台 Windows 要共享同一车队时，在现有局域网另行部署一套 HTTPS 协调服务，由管理员预置只读端和唯一写端的信任信息。 [共享协调服务部署](https://github.com/Hr-Senerity/zkxs-app/blob/dev/computer/tools/fleet_coordinator/README.md)

在「车辆连接管理」选择「刷新配对码」可换码，已登记终端保持配对。车辆停稳并释放控制租约后，部署用户可用 `bash /opt/zkxs/scripts/connect.sh --user nvidia --vehicle zkxs-001 observe <terminal-id>` 将指定终端改为只读，保留现有配对。终端通过既有会话刷新读取权限。再次授予操控使用 `allow <terminal-id>`。

### 部署文件导航

| 用途 | 从哪里进入 |
| --- | --- |
| Orin NX 安装、更新和构建镜像 | 宿主从 main 检出运行 [scripts/deploy.sh](scripts/deploy.sh)。`--check` 调用 [preflight_deploy.py](scripts/preflight_deploy.py) 检查宿主，调用 [resolve_docker_sources.py](scripts/resolve_docker_sources.py) 检查基础镜像。安装准备运行文件及 systemd 单元，并在对应容器中调用 [build-workspace.sh](scripts/build-workspace.sh) 构建各自安装目录。 |
| 日常启停与配对 | [scripts/start.sh](scripts/start.sh) 启动 [zkxs.service](docker/zkxs.service) 并对齐 Compose，`--reload` 显式重启选定角色。停机用 `systemctl stop zkxs.service`。桌面「车辆连接管理」或已安装的 [connect.sh](scripts/connect.sh) 访问 [connect_identity.py](scripts/connect_identity.py)，使用部署用户的本车身份与授权库。 |
| 内部运行链 | `zkxs.service` 调用已安装的 [docker/deploy.sh](docker/deploy.sh)，合并两个角色的 `compose.yaml` 和 [compose.deploy.yaml](docker/compose.deploy.yaml)。容器内 [run-launch.sh](docker/run-launch.sh) 加载 Jazzy 和本角色安装目录，再启动 `track_launch`。发现及 NX 指标分别由 [zkxs-discovery.service](docker/zkxs-discovery.service) 和 [zkxs-nx-resources.service](docker/zkxs-nx-resources.service) 管理。 |
| 平时开发与原生依赖 | 各角色目录的 `Dockerfile`、`compose.dev.yaml` 和 `colcon-defaults.yaml` 用于构建、开发容器和分角色 colcon。core 部署构建还调用 [build-mola.sh](docker/robot_core/build-mola.sh)，读取同目录的锁文件和补丁。vision Dockerfile 读取 `jetson-runtime.sha256` 校验 NVIDIA 运行库。 [Core 开发](docker/robot_core/README.md#jetson-开发容器) · [Vision 开发](docker/vision/README.md) |
| 可选宿主设备设置 | 联合部署默认使用 [USB 投影服务和定时器](docker/robot_core/deploy/)。只有需要固定底盘节点或给指定相机开 USB 总线权限时才填 `ROBOT_STM32_BY_ID` 或 `ROBOT_ORBBEC_SERIAL`／`ROBOT_USB_USER_GID`。 [设备范围与权限](docker/robot_core/README.md#usb-设备) |
| 兼容与历史入口 | `docker/deploy.sh install` 和 `--build` 是旧命令转发。两个 `compose.host.yaml` 保留给旧命令，默认 Compose 已使用 host 网络。旧单容器 `zkxs-robot-core.service` 与联合 `zkxs.service` 互斥。 [旧单容器路径](docker/robot_core/README.md#旧单容器部署参考) |

## 分支合并

根 `README.md` 随分支独立维护。合入开发代码时，在接收分支运行 `bash scripts/merge-code.sh dev/robot_core` 或 `bash scripts/merge-code.sh dev/vision`。脚本保留接收分支的根 README，其他冲突处理后再执行 `git commit`。
