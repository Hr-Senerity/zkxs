# zkxs

履带机器人 V2 的开发仓库，覆盖 ROS 2 Jazzy 车载软件、STM32 底盘固件和联调配置。

```text
zkxs/
├─ docker/          双容器配置、USB 部署与一键部署脚本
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

`main` 为集成主分支。`dev/robot_core` 用于车载运行栈开发，`dev/vision` 用于视觉开发。两个开发分支从同一 `main` 基线开始。

车端网关提供本车地图、位姿、状态和任务接口，各车独立执行导航和底盘控制。车队协调器的源码、测试和协议由 [zkxs-app](https://github.com/Hr-Senerity/zkxs-app/tree/dev/computer/tools/fleet_coordinator) 维护，随 Windows App 构建。

## ROS 2 开发构建

每个容器的开发构建模板放在自己的 Docker 配置目录。构建 `robot_core` 前先初始化 [Orbbec 源码子模块](docker/robot_core/README.md)。在各自的开发容器中，从仓库根目录运行相应命令：

```bash
COLCON_DEFAULTS_FILE="$PWD/docker/robot_core/colcon-defaults.yaml" colcon build
COLCON_DEFAULTS_FILE="$PWD/docker/vision/colcon-defaults.yaml" colcon build
```

两套模板都从 `model/` 发现 ROS 包。`robot_core` 选择 `track_launch`、本车设备包及 Nav2 实车依赖闭包，`vision` 仅选择 `track_launch`。两套构建目录分别位于 `build/`、`install/` 和 `log/` 下。启动资源分别在 `track_launch/robot_core/` 和 `track_launch/vision/`。

## Jetson 双容器部署

在已安装 Docker Engine、Compose v2 和 NVIDIA Container Toolkit 的 ARM64 Jetson 上，准备两份开发工作树。用同一 Compose 项目管理两个原有服务。将项目与检出目录配置到 root 管理的 `/etc/zkxs/robot-core.env`：

```ini
ROBOT_COMPOSE_PROJECT=zkxs-dev
ZKXS_CORE_WORKTREE=/home/nvidia/zkxs-dev/robot_core
ZKXS_VISION_WORKTREE=/home/nvidia/zkxs-dev/vision
ROBOT_USB_DEV_DIR=/dev/zkxs-robot-core-dev-worktree
ZKXS_DEPLOY_USER=nvidia
ZKXS_VEHICLE_ID=zkxs-001
ZKXS_GATEWAY_ADDRESSES=127.0.0.1
```

`ZKXS_GATEWAY_ADDRESSES` 使用逗号分隔，只加入该车实际提供 V1 的图传侧、车队侧地址。手动配置过旧身份目录时设置 `ZKXS_GATEWAY_LEGACY_DIR`。迁移要求旧网关停止写入，部署会拒绝复制仍在使用的旧库。部署用户的 `~/connect/<vehicle_id>/` 保留该车证书、私钥、授权库与 `配对码.txt`。首次可提前放入同目录下仅本人可读的 `预设配对码.txt`。重复部署沿用已有值，不在构建输出显示配对码。

Jetson 桌面「车辆连接管理」提供查看配对码、允许指定终端操控、普通换码和终端丢失。部署时检测到 Zenity 即安装图形菜单。选择「允许此终端操控」后从已配对终端列表选取目标，选择「刷新配对码」后确认换码，已登记终端保持连接。未安装 Zenity 时，桌面入口打开终端菜单，也可运行 `bash /opt/zkxs/scripts/connect.sh --user nvidia --vehicle zkxs-001 desktop`。Avahi 已安装时，部署的宿主发现服务广播车辆 ID、API 和显示名。

已停稳并释放控制租约后，部署用户可运行 `bash /opt/zkxs/scripts/connect.sh --user nvidia --vehicle zkxs-001 observe <terminal-id>`，将指定终端恢复为只读，保留现有配对。终端通过既有会话刷新读取权限；再次授予操控使用 `allow <terminal-id>`。

首次部署或改动镜像定义后，在 Jetson 的 core 检出中执行。先按部署环境文件配置两份实际挂载工作树。首次只需构建缺失镜像，已存在的旧 core 镜像用以下命令显式迁移。

```bash
git submodule update --init --recursive -- model/drivers/OrbbecSDK_ROS2 model/planning/navigation2
git submodule update --init -- model/localization/mola
sudo bash scripts/deploy.sh --build-images robot_core
sudo bash scripts/start.sh
```

仅更新源码时，先在两份挂载工作树中快进拉取各自分支，再在 core 检出运行。

```bash
sudo bash scripts/deploy.sh --update
sudo bash scripts/start.sh --reload all
```

部署脚本从 Jetson 宿主机运行，准备阶段保存旧配置和镜像回退标签到 `/var/backups/zkxs/`，由容器构建各自工作区。仅更新复用运行容器。常规 `start.sh` 重复调用保持同一批进程，源码更新后显式 `--reload` 才重启选定服务。运行入口仍由 `zkxs.service` 管理开机自启。回退时按备份的 `images.txt` 恢复旧镜像标签，恢复 `runtime.tar` 中的配置，使用旧源码及对应构建产物再启动。

日常启停用 `sudo systemctl start zkxs.service` 和 `sudo systemctl stop zkxs.service`。单元依赖 Docker 和现有 USB 投影服务，启动先 core 后 vision，停止顺序相反。两个容器各自由前台 `ros2 launch` 保持待命，设备和功能通过独立入口手动启动。Docker 对非零退出最多重启三次。用 `journalctl -b -u zkxs.service`、`docker inspect` 和 `docker logs` 检查单元、容器重启计数和 launch 状态。两服务继续共享宿主网络和 Fast DDS 配置。 [独立启动命令](model/launch/track_launch/README.md)
