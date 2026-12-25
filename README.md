# Aether OS · Robot Core

`dev/robot_core` 用于车载运行栈开发，在 Jetson 上单独构建和运行 `robot_core`。整车双容器部署见 [main README](https://github.com/Hr-Senerity/Aether_OS/blob/main/README.md#jetson-双容器部署)。

## Jetson 单容器部署

使用已安装 Docker Engine、Compose v2 和 `python3-yaml` 的 Jetson Orin NX。用容器 UID/GID `1000:1000` 对应的普通用户检出源码。

```bash
git clone --branch dev/robot_core --single-branch https://github.com/Hr-Senerity/Aether_OS.git ~/Aether_OS-robot-core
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

按 Ctrl+C 退出前台 launch，在原终端执行 `core stop robot_core` 停止独立实例。如果前台仍在运行，可在另一终端执行 `sudo docker stop aether-dev-robot-core-robot_core-1`。

## 分支合并

根 `README.md` 随分支独立维护。跨分支合并时保留接收分支的根 README，解决其余冲突并审核后再提交。
