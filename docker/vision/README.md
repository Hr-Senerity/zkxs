# vision 容器环境

用于 Jetson Orin NX 的 `linux/arm64` 视觉环境。镜像基于 Ubuntu 24.04 的 ROS 2 Jazzy，包含 `cv_bridge`、`image_transport`、`vision_msgs` 及 Fast DDS。CUDA 12.6 用户态库和 TensorRT 10.3 C++ 运行库取自 NVIDIA Jetson 软件仓库，版本与校验和记录在 `jetson-runtime.sha256`。程序、模型、TensorRT Python 绑定与 C++ 开发头文件随选定的视觉实现另行加入。

当前依赖按实测的 Jetson Linux 36.4.3 规划。升级 NX 的 JetPack/L4T 时需重新验证库与驱动兼容性。镜像构建可在有 ARM64 构建能力的 Docker 主机上进行。运行时要求 NX 已安装 NVIDIA Container Toolkit，并在 Docker 中注册 `nvidia` runtime。Compose 只为 `vision` 选择该 runtime，容器以 UID/GID `1000:1000` 非特权运行，无 USB 映射和对外端口。

从仓库根目录执行，要求 Docker Engine 和 Compose v2.24.4 或更新版本。

```bash
docker compose --project-directory . -f docker/vision/compose.yaml config --quiet
docker compose --project-directory . -f docker/vision/compose.yaml build
docker compose --project-directory . -f docker/vision/compose.yaml run --rm vision
```

最后一行在已配置 NVIDIA runtime 的 NX 上运行。默认进入 Jazzy shell，供环境检查。真实 GPU 访问和推理性能需要在 NX 上验证。若运行用户无法打开 GPU 设备，应先核对宿主设备组，再补充所需数字组 ID。

默认加入内部 `robot_ros` 网络，用 Fast DDS UDP，`ROS_DOMAIN_ID` 默认 `42`。工程局域网调试可叠加 `-f docker/vision/compose.host.yaml`，同时为 `robot_core` 启用其 host 配置。

## 与 robot_core 合用

两个分支的文件都进入同一工作树后，从仓库根目录执行。

```bash
docker compose --project-directory . -p zkxs \
  -f docker/robot_core/compose.yaml -f docker/vision/compose.yaml config --quiet
docker compose --project-directory . -p zkxs \
  -f docker/robot_core/compose.yaml -f docker/vision/compose.yaml build
```
