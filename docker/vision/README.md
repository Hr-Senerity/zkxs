# vision 容器环境

用于 Jetson Orin NX 的 `linux/arm64` 视觉环境。镜像基于 Ubuntu 24.04 ROS 2 Jazzy，包含 `cv_bridge`、`image_transport`、`vision_msgs` 和 Fast DDS。CUDA 12.6、TensorRT 10.3 的 C++ 运行库、头文件和 ONNX parser 取自 NVIDIA Jetson 软件仓库。每个包按 `jetson-runtime.sha256` 下载和完整校验。CUDA 头文件在 `$CUDA_HOME/targets/aarch64-linux/include`。可用 `-lnvinfer -lnvinfer_plugin -lnvonnxparser -lcudart` 链接所需库。Jetson r36.4 的 TensorRT 10.3 Python 包依赖 Python 3.10，Jazzy Noble 使用 Python 3.12，因此此镜像采用 C++ 绑定。视觉应用和模型另行开发。

当前依赖按实测的 Jetson Linux 36.4.3 规划。升级 NX 的 JetPack/L4T 时需重新验证库与驱动兼容性。镜像构建可在有 ARM64 构建能力的 Docker 主机上进行。运行时要求 NX 已安装 NVIDIA Container Toolkit，并在 Docker 中注册 `nvidia` runtime。Compose 只为 `vision` 选择该 runtime，容器以 UID/GID `1000:1000` 非特权运行，无 USB 映射和对外端口。

从仓库根目录执行，要求 Docker Engine 和 Compose v2.24.4 或更新版本。

```bash
docker compose --project-directory . -f docker/vision/compose.yaml config --quiet
docker compose --project-directory . -f docker/vision/compose.yaml build
docker compose --project-directory . -f docker/vision/compose.yaml run --rm vision
```

最后一行在已配置 NVIDIA runtime 的 NX 上运行。默认进入 Jazzy shell，供环境检查。真实 GPU 访问和推理性能需要在 NX 上验证。若运行用户无法打开 GPU 设备，应先核对宿主设备组，再补充所需数字组 ID。

默认加入内部 `robot_ros` 网络，用 Fast DDS UDP，`ROS_DOMAIN_ID` 默认 `42`。工程局域网调试可叠加 `-f docker/vision/compose.host.yaml`，同时为 `robot_core` 启用其 host 配置。

## 目标机源检查

NX 的 Docker Hub 直连失败时，已从 DaoCloud 核对以下两个索引摘要并完整拉取对应的 ARM64 基础镜像。Ubuntu Noble ARM64、ROS Noble 和 Jetson r36.4 软件源可访问。cuBLAS 大包通过 1 MiB HTTP Range 探测，15 个锁定包的版本和 SHA-256 与目标机取得的 NVIDIA 索引一致。实际构建也分别下载和完整校验这 15 个包。

```bash
export ROS_BASE_IMAGE=docker.m.daocloud.io/library/ros:jazzy-ros-base-noble@sha256:00b8d47a6e6384a2834e3d01fa87ae767876543baa574f2d64a75c04ea33c698
export UBUNTU_BASE_IMAGE=docker.m.daocloud.io/library/ubuntu:24.04@sha256:73b999393d07f2bf65a40373778a44dc9a6d54ad7718d29247d8ff9413c4d6a8
```

## 与 robot_core 合用

两个分支的文件都进入同一工作树后，从仓库根目录执行。

```bash
docker compose --project-directory . -p zkxs \
  -f docker/robot_core/compose.yaml -f docker/vision/compose.yaml config --quiet
docker compose --project-directory . -p zkxs \
  -f docker/robot_core/compose.yaml -f docker/vision/compose.yaml build
```
