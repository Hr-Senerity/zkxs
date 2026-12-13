# zkxs · Robot Core

本页适用于已包含源码整合的目标分支。示例使用本地 `feature/core-source-integration`，不假定该分支已发布。整车双容器部署见 [main README](https://github.com/Hr-Senerity/zkxs/blob/main/README.md#jetson-双容器部署)。

## Jetson 单容器部署

使用已安装 Docker Engine 和 Compose v2 的 Jetson Orin NX。用容器 UID/GID `1000:1000` 对应的普通用户，从已取得目标提交的本地仓库或已发布的目标分支检出源码。以下假定 Jetson 已有该分支的独立检出。

```bash
cd ~/zkxs-robot-core
git branch --show-current
test -f docker/robot_core/core-package-options.cmake || exit 1
git submodule update --init --recursive -- model/planning/navigation2
```

准备 Core 专用的 USB 设备目录，然后只构建并启动 `robot_core`。

```bash
export ROBOT_USB_DEV_DIR=/dev/zkxs-robot-core-dev-worktree
sudo env ROBOT_USB_DEV_DIR="$ROBOT_USB_DEV_DIR" \
  bash docker/robot_core/deploy/project-usb-devices.sh

core() {
  sudo env ROBOT_USB_DEV_DIR="$ROBOT_USB_DEV_DIR" \
    ROBOT_CORE_IMAGE=zkxs/robot_core:dev-standalone docker compose \
    --project-directory "$PWD" -p zkxs-dev-robot-core \
    -f docker/robot_core/compose.yaml -f docker/robot_core/compose.dev.yaml "$@"
}

core up -d --build robot_core &&
core exec -T robot_core bash scripts/build-workspace.sh robot_core &&
core exec robot_core bash docker/run-launch.sh robot_core
```

Orbbec 和 MOLA 全量源码随 zkxs 维护，Nav2 仍为官方子模块。Core 只执行一次 `colcon build`，读取 `docker/robot_core/colcon-defaults.yaml`，产物位于 `build/robot_core`、`install/robot_core` 和 `log/robot_core`。开发容器的主启动入口默认待命，可从容器内独立启动所需功能。USB 热插拔刷新见 [Core 容器说明](docker/robot_core/README.md#jetson-开发容器)。需要独立测试车端 API 时，见 [网关独立启用](model/Connect/zkxs_vehicle_gateway/README.md#独立启用)。

从旧子模块布局升级时，先保存各子模块的本地修改，停旧 Core 后优先采用新检出。详见 [Core 一次构建和升级](docker/robot_core/README.md#core-一次构建)。

按 Ctrl+C 退出前台 launch，再用 `core stop robot_core` 停止容器。

## 分支合并

根 `README.md` 随分支独立维护。合入共享代码时，在接收分支运行 `bash scripts/merge-code.sh main`。脚本保留接收分支的根 README，其他冲突处理后再执行 `git commit`。
