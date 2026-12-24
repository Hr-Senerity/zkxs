# zkxs · Robot Core

本页用于 `future/robot_core` 的本地候选代码与 Core 单容器开发。正式部署分支见 [main 的双容器部署说明](https://github.com/Hr-Senerity/zkxs/blob/main/README.md#jetson-双容器部署)。先用 `git status -sb` 核对当前分支与未提交改动。下列硬件选型步骤只适用于已包含[公共硬件表](model/common/zkxs_device_launch/config/hardware.yaml)的版本。

## Jetson 双容器部署

底盘启动入口由车型决定。履带用 `devices.track_drive.startup` 和 `ros2 launch track_launch track_drive.launch.py`。松灵用 `devices.ranger_mini.startup` 和 `ros2 launch ranger_mini_launch ranger_mini.launch.py`。两者均由车型配置选择独立 SDK，自动与手动共用同一底盘互斥锁。升级时同步构建公共启动包、车型包和 SDK。

每个车型独立维护 `<车型>_sdk`、`<车型>_launch` 和 `<车型>_sensor_kit`。预检要求 `ZKXS_VEHICLE_TYPE`、车型包声明的硬件 profile 和硬件表的车型键一致。Track 的串口匹配码在硬件表与 SDK 参数文件中都必须等于固件规定的 `0x5A4B0001`。SocketCAN 不使用这个字段。`chassis_type` 限定可声明的模式，实际可用模式由 SDK 实时上报。

在 NX 宿主机使用部署用户拥有的完整 Linux 检出，确认 Docker Compose v2、NVIDIA 运行时、Python 3 和 `python3-yaml` 可用。自动发现另需 Avahi 和 Python D-Bus。固件单独交付，`track` 使用 STM32 串口 V2，底盘类型 `diff_t`，心跳匹配码 `0x5A4B0001`。板端、NX 和 App 须配套更新。首次接入先核对串口、急停配置、网口与相机安装。停稳车辆、结束任务并释放控制权后再切换运行版本。

1. 核对 [docker/zkxs.env](docker/zkxs.env) 的部署用户、唯一车号、端口与五项选型。两种雷达都要在 `ZKXS_LIDAR_HOST_INTERFACE` 手填 NX 实际雷达专口。首次部署后保留 `ZKXS_VEHICLE_ID`，换网不改号。默认车型为 `track`。[RANGER MINI 3.0](model/launch/ranger_mini_launch/README.md) 选择 `ranger_mini`，默认只读，使用 SocketCAN、Airy 与内置 IMU，七项业务与 Track 对齐，车型允许视觉功能 1、2，但相机禁用。只读 CAN 下 Nav2 与整组业务无法启动。下文以 Track 为例，支持 Airy、MID-360S 及各自内置定位 IMU、Gemini 345Lg、Orin NX。旧 Track 缺省型号使用默认值。不要用空值表示禁用。
2. 设备启停、驱动参数、业务开关及视觉许可分别见 [车型入口](model/launch/track_launch/README.md)。首次升级公共启动包、改变硬件或切换 DDS 后完整部署两个角色。
3. 从仓库根目录执行下列命令。先确认预检通过。两套镜像仅在缺失或构建输入变化时需要重建，按提示为 `deploy.sh` 增加 `--build-images robot_core|vision|all` 中的相应选项。

```bash
test -f model/common/zkxs_device_launch/config/hardware.yaml &&
sudo bash scripts/deploy.sh --check &&
sudo bash scripts/deploy.sh &&
sudo bash scripts/start.sh
```

完整部署和源码增量更新都会停止业务。安装后执行 `start.sh` 创建或更新正式容器。若部署中断，检查 `/var/lib/zkxs/deployment.json` 的失败阶段，修复后重新完整部署。不要手改状态、删除任务账本或临时用 Docker 绕过启动检查。车号冲突时恢复原车号，跨车移交须另行处理旧身份与业务数据。

正式 Core 有身份时自动运行网关、Task 和仲裁器，Vision 节点常驻待命。默认只自动拉起 Sensor Kit。Track 的雷达、底盘和相机分别手动启动。定位、建图和导航由 Task 按需管理。用 `sudo systemctl is-active zkxs.service` 和两个容器的日志、设备诊断及 App 状态逐层核对。

运行入口已合并到 `scripts/start.sh`。旧部署首次切换须完整执行上面的部署流程，让 systemd 使用新入口。日常启动用 `sudo bash scripts/start.sh`，单独重载用 `sudo bash scripts/start.sh --reload robot_core` 或 `--reload vision`。`--reload all` 同时重启已有的两个容器。各重载命令沿用容器镜像、环境和挂载，目标不存在或需要重建时用整车启动。停稳、结束任务并释租后可执行 `sudo bash scripts/start.sh --stop`，先停 Vision 再停 Core，保留下次开机自启。

## Jetson 单容器部署

使用已安装 Docker Engine 和 Compose v2 的 Jetson Orin NX。用容器 UID/GID `1000:1000` 对应的普通用户检出源码。

```bash
git clone --branch future/robot_core --single-branch https://github.com/Hr-Senerity/zkxs.git ~/zkxs-robot-core
cd ~/zkxs-robot-core
git submodule update --init --recursive -- model/planning/navigation2
```

单容器供独立调试。刚克隆的检出只含已推送版本，先确认是否存在上述硬件表。Orbbec 与 MOLA 随源码检出。使用独立的 USB 设备目录，避免与正式服务争用相同硬件。下列命令在同一 Bash 终端执行，动态叠加 Jetson 摄像头设备权限与库挂载。

```bash
export ROBOT_USB_DEV_DIR=/dev/zkxs-robot-core-dev-worktree
sudo env ROBOT_USB_DEV_DIR="$ROBOT_USB_DEV_DIR" \
  bash docker/robot_core/deploy/project-usb-devices.sh

source docker/deploy-compose.sh
core() {
  camera_overlay | sudo env ROBOT_USB_DEV_DIR="$ROBOT_USB_DEV_DIR" \
    ROBOT_CORE_IMAGE=zkxs/robot_core:dev-standalone docker compose \
    --project-directory "$PWD" --env-file docker/zkxs.env -p zkxs-dev-robot-core \
    -f docker/robot_core/compose.yaml -f docker/robot_core/compose.dev.yaml -f - "$@"
}

core up -d --build robot_core &&
core exec -T robot_core bash scripts/build-workspace.sh robot_core &&
core exec -T robot_core bash docker/run-launch.sh robot_core
```

编译读取 `docker/robot_core/colcon-defaults.yaml`，产物位于 `build/robot_core`、`install/robot_core` 和 `log/robot_core`。开发容器的主启动入口默认待命，可从容器内独立启动所需功能。USB 热插拔刷新见 [Core 容器说明](docker/robot_core/README.md#jetson-开发容器)。需要独立测试车端 API 时，见 [网关独立启用](model/connect/zkxs_vehicle_gateway/README.md#独立启用)。

在另一个同配置终端检查或停止容器。开发联合入口未提供身份时会保持待命。结束调试时用 `sudo docker stop zkxs-dev-robot-core-robot_core-1` 停止这个独立实例。

## 分支合并

根 `README.md` 随分支独立维护。跨分支合并时保留接收分支的根 README，解决其余冲突并审核后再提交。
