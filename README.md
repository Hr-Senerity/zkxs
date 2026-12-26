# Aether OS · Robot Core

`future/robot_core` 用于候选版本集成与 Core 单容器开发。部署前用 `git status -sb` 核对当前分支与未提交改动，按[公共硬件表](model/common/aether_device_launch/config/hardware.yaml)选择车型和设备。

## 从旧版切换

1. 先在旧终端核对车辆停稳、无活动任务、无控制租约。停止 Foxglove，关闭旧版连接管理。在旧检出执行 `sudo bash scripts/start.sh --stop`。查明独立开发容器、旧 USB 和采样服务的归属，再停用原 `zkxs.service` 的开机启动及旧发现、资源采样和 USB 定时器。确认没有旧服务继续占用设备、网口、网关端口或部署锁。不要删除锁文件或直接强停业务。确认旧版退出后，将旧版专用的 `/etc/udev/rules.d/99-zkxs-usb.rules` 备份到规则目录外并停用，防止它覆盖新配置。回退前先撤下新规则并恢复原规则。
2. 使用独立 Linux 检出 `~/Aether_OS` 和空的双角色编译、安装目录。按原车逐项填写 `docker/aether.env`，保留车号、部署用户、端口、专口、车型、证书、地图与历史数据。保留 `/home/<用户>/connect/<车号>`，妥善备份并核对工作区的地图和任务账本。旧收据仅供追溯，禁止把旧安装改名复用。首次必须完整部署。旧环境冲突时先排除占用，切勿同时启动两套。
3. 原 `zkxs-lidar` 或 `zkxs-airy` 仅在受管 UUID、网口和配置相符时原位更名为 `aether-lidar`。核对预检报告，勿更改业务网。部署后核对两容器、`aether-discovery.service`、`aether-nx-resources.service` 与 `aether-robot-core-usb.timer`。Aether Pilot 用 `_aether-robot._tcp` 搜索或手填原地址，V1 默认 HTTPS 端口仍为 8443。
4. 需要回退时，先按同样的停稳、无任务、释租要求停止新版本，停用新服务及定时器，核清原工作树、网络连接名和数据备份，再恢复旧版。旧版无法识别新连接名时，先按原记录复核并恢复受管连接名和 UUID。

## Jetson 双容器部署

底盘启动入口由车型决定。履带用 `devices.track_drive.startup` 和 `ros2 launch track_launch track_drive.launch.py`。松灵用 `devices.ranger_mini.startup` 和 `ros2 launch ranger_mini_launch ranger_mini.launch.py`。两者均由车型配置选择独立 SDK，自动与手动共用同一底盘互斥锁。升级时同步构建公共启动包、车型包和 SDK。

每个车型独立维护 `<车型>_sdk`、`<车型>_launch` 和 `<车型>_sensor_kit`。预检要求 `AETHER_VEHICLE_TYPE`、车型包声明的硬件 profile 和硬件表的车型键一致。Track 的串口匹配码在硬件表与 SDK 参数文件中都必须等于固件规定的 `0x5A4B0001`。SocketCAN 不使用这个字段。`chassis_type` 标识底盘类型，实际可用模式由 SDK 实时上报。

在 NX 宿主机使用部署用户拥有的完整 Linux 检出，确认 Docker Compose v2、NVIDIA 运行时、Python 3 和 `python3-yaml` 可用。自动发现另需 Avahi 和 Python D-Bus。固件单独交付，`track` 使用 STM32 串口 V2，底盘类型 `diff_t`，心跳匹配码 `0x5A4B0001`。板端、NX 和 App 须配套更新。首次接入先核对串口、急停配置、网口与相机安装。停稳车辆、结束任务并释放控制权后再切换运行版本。

1. 核对 [docker/aether.env](docker/aether.env) 的部署用户、唯一车号、端口与五项选型。两种雷达都要在 `AETHER_LIDAR_HOST_INTERFACE` 手填 NX 实际雷达专口。首次部署后保留 `AETHER_VEHICLE_ID`，换网不改号。默认车型为 `track`。[RANGER MINI 3.0](model/launch/ranger_mini_launch/README.md) 选择 `ranger_mini`，默认只读，使用 SocketCAN、Airy 与内置 IMU，七项业务与 Track 对齐，车型允许视觉功能 1、2，但相机禁用。只读 CAN 下 Nav2 与整组业务无法启动。下文以 Track 为例，支持 Airy、MID-360S 及各自内置定位 IMU、Orin NX。[Track 相机](model/drivers/orbbec_drive/README.md)默认 Gemini 345Lg（`orbbec_gemini_345lg`），换用 Gemini 336L 时设 `AETHER_CAMERA_MODEL=orbbec_gemini_336l`，两角色同步选型并完整部署。相机仍默认手动启动。旧 Track 缺省型号使用默认值。不要用空值表示禁用。
2. 设备启停、驱动参数、业务开关及视觉许可分别见 [车型入口](model/launch/track_launch/README.md)。首次升级公共启动包、改变硬件或切换 DDS 后完整部署两个角色。
3. 从仓库根目录执行下列命令。先确认预检通过。两套镜像仅在缺失或构建输入变化时需要重建，按提示为 `deploy.sh` 增加 `--build-images robot_core|vision|all` 中的相应选项。

```bash
test -f model/common/aether_device_launch/config/hardware.yaml &&
sudo bash scripts/deploy.sh --check &&
sudo bash scripts/deploy.sh &&
sudo bash scripts/start.sh
```

完整部署和源码增量更新都会停止业务。安装后执行 `start.sh` 创建或更新正式容器。若部署中断，检查 `/var/lib/aether/deployment.json` 的失败阶段，修复后重新完整部署。不要手改状态、删除任务账本或临时用 Docker 绕过启动检查。车号冲突时恢复原车号，跨车移交须另行处理旧身份与业务数据。

正式 Core 有身份时自动运行网关、Task 和仲裁器，Vision 节点常驻待命。默认只自动拉起 Sensor Kit。Track 的雷达、底盘和相机分别手动启动。定位、建图和导航由 Task 按需管理。用 `sudo systemctl is-active aether.service` 和两个容器的日志、设备诊断及 App 状态逐层核对。

运行入口已合并到 `scripts/start.sh`。旧部署首次切换须完整执行上面的部署流程，让 systemd 使用新入口。日常启动用 `sudo bash scripts/start.sh`，单独重载用 `sudo bash scripts/start.sh --reload robot_core` 或 `--reload vision`。`--reload all` 同时重启已有的两个容器。各重载命令沿用容器镜像、环境和挂载，目标不存在或需要重建时用整车启动。停稳、结束任务并释租后可执行 `sudo bash scripts/start.sh --stop`，先停 Vision 再停 Core，保留下次开机自启。

**静态联验范围**　2026-12-25，Orin NX 完成 Core 68 包和 Vision 7 包冷构建及重启复核。随后增量更新车端，Windows Aether Pilot 从 0.0.102 覆盖安装测试版 0.0.103，原配对保留。已验证持租降权、重新授权和空地图提示。底盘、雷达与相机均未启动，未验证运动或媒体链路。

## Jetson 单容器部署

使用已安装 Docker Engine 和 Compose v2 的 Jetson Orin NX。用容器 UID/GID `1000:1000` 对应的普通用户检出源码。

```bash
git clone --branch future/robot_core --single-branch https://github.com/Hr-Senerity/Aether_OS.git ~/Aether_OS-robot-core
cd ~/Aether_OS-robot-core
git submodule update --init --recursive -- model/planning/navigation2
```

单容器供独立调试。在 [docker/aether.env](docker/aether.env) 中选择车型和设备，按实机填写 `AETHER_LIDAR_HOST_INTERFACE`。Orbbec 与 MOLA 随源码检出。使用独立的 USB 设备目录，避免与正式服务争用相同硬件。下列命令在同一 Bash 终端执行，动态叠加 Jetson 摄像头设备权限与库挂载。

```bash
export ROBOT_USB_DEV_DIR=/dev/aether-robot-core-dev-worktree
sudo env ROBOT_USB_DEV_DIR="$ROBOT_USB_DEV_DIR" \
  bash docker/robot_core/deploy/project-usb-devices.sh

source docker/deploy-compose.sh
core() {
  camera_overlay | sudo env ROBOT_USB_DEV_DIR="$ROBOT_USB_DEV_DIR" \
    ROBOT_CORE_IMAGE=aether/robot_core:dev-standalone docker compose \
    --project-directory "$PWD" --env-file docker/aether.env -p aether-dev-robot-core \
    -f docker/robot_core/compose.yaml -f docker/robot_core/compose.dev.yaml -f - "$@"
}

core up -d --build robot_core &&
core exec -T robot_core bash scripts/build-workspace.sh robot_core &&
core exec -T robot_core bash docker/run-launch.sh robot_core
```

编译读取 `docker/robot_core/colcon-defaults.yaml`，产物位于 `build/robot_core`、`install/robot_core` 和 `log/robot_core`。开发容器的主启动入口默认待命，可从容器内独立启动所需功能。USB 热插拔刷新见 [Core 容器说明](docker/robot_core/README.md#jetson-开发容器)。需要独立测试车端 API 时，见 [网关独立启用](model/connect/aether_vehicle_gateway/README.md#独立启用)。

在另一个同配置终端检查或停止容器。开发联合入口未提供身份时会保持待命。结束调试时用 `sudo docker stop aether-dev-robot-core-robot_core-1` 停止这个独立实例。

## 分支合并

根 `README.md` 随分支独立维护。跨分支合并时保留接收分支的根 README，解决其余冲突并审核后再提交。
