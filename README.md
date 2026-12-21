# zkxs · Robot Core

本页用于 `future/robot_core` 的本地候选代码与 Core 单容器开发。正式部署分支见 [main 的双容器部署说明](https://github.com/Hr-Senerity/zkxs/blob/main/README.md#jetson-双容器部署)。先用 `git status -sb` 核对当前分支与未提交改动。下列硬件选型步骤只适用于已包含[公共硬件表](model/common/zkxs_device_launch/config/hardware.yaml)的版本。

## Jetson 双容器部署

在 NX 宿主机使用部署用户拥有的完整 Linux 检出，确认 Docker Compose v2、NVIDIA 运行时、Python 3 和 `python3-yaml` 可用。自动发现另需 Avahi 和 Python D-Bus。固件单独交付，Track 使用 D6 V2。首次接入先核对串口、急停配置、网口与相机安装。停稳车辆、结束任务并释放控制权后再切换运行版本。

1. 核对 [docker/zkxs.env](docker/zkxs.env) 的部署用户、唯一车号、端口与五项选型。当前只登记 Track D6、Airy 和其内置定位 IMU、Gemini 345Lg、Orin NX。旧 Track 缺省型号使用默认值。不要用空值表示禁用。
2. 设备启停、驱动参数、业务开关及视觉许可分别见 [车型入口](model/launch/track_launch/README.md)。首次升级公共启动包、改变硬件或切换 DDS 后完整部署两个角色。
3. 从仓库根目录执行下列命令。先确认预检通过。两套镜像仅在缺失或构建输入变化时需要重建，按提示为 `deploy.sh` 增加 `--build-images robot_core|vision|all` 中的相应选项。

```bash
test -f model/common/zkxs_device_launch/config/hardware.yaml &&
sudo bash scripts/deploy.sh --check &&
sudo bash scripts/deploy.sh &&
sudo bash scripts/start.sh --reload all
```

`--reload all` 用于让已有服务重新加载两端代码。首次安装且服务未运行时，最后一行可用 `sudo bash scripts/start.sh`。正式 Core 有身份时自动运行网关、Task 和仲裁器，Vision 节点常驻待命。默认只自动拉起 Sensor Kit，雷达、底盘和相机分别手动启动。定位、建图和导航由 Task 按需管理。用 `sudo systemctl is-active zkxs.service` 和两个容器的日志、设备诊断及 App 状态逐层核对。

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

根 `README.md` 随分支独立维护。合入共享代码时，在接收分支运行 `bash scripts/merge-code.sh main`。脚本保留接收分支的根 README，其他冲突处理后再执行 `git commit`。
