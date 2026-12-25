# Aether OS · Vision

`dev/vision` 用于视觉开发，在 Jetson 上单独构建和运行 `vision`。整车双容器部署见 [main README](https://github.com/Hr-Senerity/Aether_OS/blob/main/README.md#jetson-双容器部署)。

## Jetson 单容器部署

使用已安装 Docker Engine、Compose v2 和 NVIDIA Container Toolkit 的 Jetson Orin NX。Docker 须已注册 `nvidia` 运行时。用容器 UID/GID `1000:1000` 对应的普通用户检出源码。

```bash
git clone --branch dev/vision --single-branch https://github.com/Hr-Senerity/Aether_OS.git ~/Aether_OS-vision
cd ~/Aether_OS-vision

vision() {
  sudo env ROBOT_VISION_IMAGE=aether/vision:dev-standalone docker compose \
    --project-directory "$PWD" --env-file docker/aether.env -p aether-dev-vision \
    -f docker/vision/compose.yaml -f docker/vision/compose.dev.yaml "$@"
}

vision up -d --build vision &&
vision exec -T vision bash scripts/build-workspace.sh vision &&
vision exec -e ROS_DOMAIN_ID=84 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  vision bash docker/run-launch.sh vision
```

编译读取 `docker/vision/colcon-defaults.yaml`，产物位于 `build/vision`、`install/vision` 和 `log/vision`。[车型选型](docker/aether.env)与正式部署共用，默认 Track。入口按车型加载 Vision 并待命。示例使用独立 ROS 域 84 和本机发现，联调时图像源须在同一域。开发容器未挂载正式 NV12 套接字，独立图像调试可按下述容器说明使用 `color_input:=raw`。运行时依赖和 GPU 核验见 [Vision 容器说明](docker/vision/README.md)。

按 Ctrl+C 退出前台 launch，再用 `vision stop vision` 停止容器。

## 分支合并

根 `README.md` 随分支独立维护。跨分支合并时保留接收分支的根 README，解决其余冲突并审核后再提交。
