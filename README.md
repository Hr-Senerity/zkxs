# zkxs · Vision

`dev/vision` 用于视觉开发，在 Jetson 上单独构建和运行 `vision`。整车双容器部署见 [main README](https://github.com/Hr-Senerity/zkxs/blob/main/README.md#jetson-双容器部署)。

## Jetson 单容器部署

使用已安装 Docker Engine、Compose v2 和 NVIDIA Container Toolkit 的 Jetson Orin NX。Docker 须已注册 `nvidia` 运行时。用容器 UID/GID `1000:1000` 对应的普通用户检出源码。

```bash
git clone --branch dev/vision --single-branch https://github.com/Hr-Senerity/zkxs.git ~/zkxs-vision
cd ~/zkxs-vision

vision() {
  sudo env ROBOT_VISION_IMAGE=zkxs/vision:dev-standalone docker compose \
    --project-directory "$PWD" -p zkxs-dev-vision \
    -f docker/vision/compose.yaml -f docker/vision/compose.dev.yaml "$@"
}

vision up -d --build vision &&
vision exec -T vision bash scripts/build-workspace.sh vision &&
vision exec vision bash docker/run-launch.sh vision
```

编译读取 `docker/vision/colcon-defaults.yaml`，产物位于 `build/vision`、`install/vision` 和 `log/vision`。当前 Vision 主启动入口为待命。联调图像订阅时，Vision 与图像源使用相同 ROS 域。运行时依赖和 GPU 核验见 [Vision 容器说明](docker/vision/README.md)。

按 Ctrl+C 退出前台 launch，再用 `vision stop vision` 停止容器。

## 分支合并

根 `README.md` 随分支独立维护。合入共享代码时，在接收分支运行 `bash scripts/merge-code.sh main`。脚本保留接收分支的根 README，其他冲突处理后再执行 `git commit`。
