# vision 容器环境

用于 Jetson Orin NX 的 `linux/arm64` 视觉环境。镜像基于 Ubuntu 24.04 ROS 2 Jazzy，包含 `cv_bridge`、`image_transport`、`vision_msgs` 和 Fast DDS。CUDA 12.6、TensorRT 10.3 的 C++ 运行库、头文件、ONNX parser 及 TensorRT 的 cuDLA 依赖取自 NVIDIA Jetson 软件仓库。每个包按 `jetson-runtime.sha256` 下载和完整校验。C++ 编译时为 CUDA 指定 `-I"$CUDA_HOME/targets/aarch64-linux/include"` 和 `-L"$CUDA_HOME/targets/aarch64-linux/lib"`，再按需要链接 `-lnvinfer -lnvinfer_plugin -lnvonnxparser -lcudart`。Jetson r36.4 的 TensorRT 10.3 Python 包依赖 Python 3.10，Jazzy Noble 使用 Python 3.12，因此此镜像采用 C++ 绑定。视觉应用和模型另行开发。

当前依赖按实测的 Jetson Linux 36.4.3 规划。升级 NX 的 JetPack/L4T 时需重新验证库与驱动兼容性。镜像构建可在有 ARM64 构建能力的 Docker 主机上进行。运行时要求 NX 已安装 NVIDIA Container Toolkit，并在 Docker 中注册 `nvidia` runtime。Compose 只为 `vision` 选择该 runtime，容器以 UID/GID `1000:1000` 非特权运行，无 USB 映射。

从仓库根目录执行，要求 Docker Engine 和 Compose v2.24.4 或更新版本。

```bash
docker compose --project-directory . -f docker/vision/compose.yaml config --quiet
docker compose --project-directory . -f docker/vision/compose.yaml build
docker compose --project-directory . -f docker/vision/compose.yaml run --rm vision
```

最后一行在已配置 NVIDIA runtime 的 NX 上运行。默认进入 Jazzy shell，供环境检查。GPU 运行时实测见下文，模型推理性能待验证。若运行用户无法打开 GPU 设备，应先核对宿主设备组，再补充所需数字组 ID。

默认使用 `network_mode: host`，共享 NX 的网卡、地址、路由和端口。Compose 无端口发布。若应用启动监听，访问范围由监听地址和 NX 防火墙决定。ROS 2 使用 Fast DDS UDPv4，`ROS_DOMAIN_ID` 默认 `42`。旧命令如另行指定 host 覆盖文件，请移除对应的额外 `-f` 参数。独立开发仍使用基础配置和 `compose.dev.yaml`。

Fast DDS 从只读挂载的 `config/fastdds/profiles.xml` 在进程启动时加载配置。两个容器从同一工作树启动时共用这份文件。若从不同检出目录启动，用同一个绝对目录设置 `ZKXS_FASTDDS_CONFIG_DIR`，该目录须包含 `profiles.xml`。已有容器首次接入挂载需重建一次。之后在宿主编辑 XML，重启相关 ROS 2 进程即可，无需重建容器或镜像。

## Vision 手动构建

在挂载了工作树的 Vision 开发容器内执行。colcon 模板默认并行构建最多 4 个包，每包最多 4 路编译。使用 `bash scripts/build-workspace.sh vision` 时，可在容器内显式设置 `COLCON_PARALLEL_WORKERS` 覆盖包并发数。

```bash
cd /workspace/zkxs
source /opt/ros/jazzy/setup.bash
export COLCON_DEFAULTS_FILE="$PWD/docker/vision/colcon-defaults.yaml"
export MAKEFLAGS=-j4 CMAKE_BUILD_PARALLEL_LEVEL=4
colcon build
```

## P2 标记控制

- 正式 Vision launch 启动 `zkxs_vision_control`，初始待命。只有选定功能后订阅彩色、对齐深度和同戳彩色内参，停止后释放订阅。Core 的 Task 负责既有启停和速度源授权，Vision 只发布既有端点状态和 `/vision/cmd_vel`。Vision 角色单独生成 `2c44995` 的 `VisionCommand` 与 `VisionEndpoint`，构建范围不包含 Nav2 或 MOLA。
- 两角色共用车辆 ID 和车型。车型 vision/config/capabilities.yaml 决定允许的功能。通用包 model/vision/zkxs_vision_control/config/ 中的 apriltag.yaml 与 qr.yaml 维护米制边长和距离，空名单不开放功能。
- AprilTag 到位且确认停稳后锁存零速，既有端点仍报告 `READY`。QR 到距零速并持续观察同一内容。两项均在 Vision 内完成锁定、丢标停车和原目标重锁。跟踪细分状态与识别内容留在 Vision 内。

本机隔离验证用 `ros:jazzy-ros-base-noble`。安装 `libopencv-dev libapriltag-dev libzxing-dev ros-jazzy-cv-bridge ros-jazzy-tf2-ros ros-jazzy-ament-cmake-gtest`。源码从同一工作树只读挂载到 `/src`，在空的可写目录执行以下命令。

```bash
source /opt/ros/jazzy/setup.bash
export COLCON_DEFAULTS_FILE=/src/docker/vision/colcon-defaults.yaml
export MAKEFLAGS=-j4 CMAKE_BUILD_PARALLEL_LEVEL=4
colcon build --base-paths /src/model/vision /src/model/launch \
  /src/model/common/zkxs_nv12_frame /src/model/common/zkxs_device_launch \
  /src/model/control/zkxs_velocity_arbiter /src/docker/vision/interfaces \
  --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/vision/zkxs_vision_control --output-on-failure
```

ROS 隔离脚本接受两个安装环境。Core 对照组在单独前缀编译原 `2c44995` 的 `zkxs_task_executor`、`zkxs_velocity_arbiter` 和构建依赖 `mola_msgs`、`zkxs_mola_grid`。从 Jazzy 软件源安装 `ros-jazzy-nav2-msgs ros-jazzy-map-msgs ros-jazzy-mrpt-msgs ros-jazzy-yaml-cpp-vendor`，另安装 `nlohmann-json3-dev libyaml-cpp-dev libssl-dev`。以这四个源码包为唯一扫描范围，执行 `colcon build --packages-up-to zkxs_task_executor --cmake-args -DBUILD_TESTING=OFF`。

脚本用模拟租约、底盘反馈和合成 RGB-D 驱动实际 Task、仲裁器和正式 Vision 入口。只在专用容器或隔离 ROS 域中运行。两个角色在各自的进程中加载安装环境。

```bash
bash /src/model/vision/zkxs_vision_control/test/run_ros_isolation.sh \
  "$PWD/install/vision/setup.bash" /path/to/core/install/setup.bash
```

## 目标机源检查

联合部署时，`sudo bash scripts/deploy.sh --check` 检查本地基础镜像或远端 ARM64 清单。Docker Hub 不可达时，正式构建会按预检结果使用能访问的 DaoCloud 固定摘要。也可在 `docker/zkxs.env` 指定基础镜像。下列 `export` 用于独立 Compose 构建。

NX 的 Docker Hub 直连失败时，已从 DaoCloud 核对以下两个索引摘要并完整拉取对应的 ARM64 基础镜像。Ubuntu Noble ARM64、ROS Noble 和 Jetson r36.4 软件源可访问。cuBLAS 大包通过 1 MiB HTTP Range 探测。锁定包的版本和 SHA-256 在目标机与 NVIDIA 索引核对，实际构建按清单执行完整下载和校验。

```bash
export ROS_BASE_IMAGE=docker.m.daocloud.io/library/ros:jazzy-ros-base-noble@sha256:00b8d47a6e6384a2834e3d01fa87ae767876543baa574f2d64a75c04ea33c698
export UBUNTU_BASE_IMAGE=docker.m.daocloud.io/library/ubuntu:24.04@sha256:73b999393d07f2bf65a40373778a44dc9a6d54ad7718d29247d8ff9413c4d6a8
```

## Jetson 开发容器

以下独立等待容器供首次构建使用。联合部署的日常常驻由 [main 的双容器 systemd 单元](https://github.com/Hr-Senerity/zkxs/blob/main/README.md#jetson-双容器部署)统一管理。使用同一工作树切换启动方式时，先停止独立实例。

在 NX 以开发用户将 `dev/vision` 独立检出到 `/home/nvidia/zkxs-dev/vision`。工作树需可由容器的 UID/GID `1000:1000` 写入。开发覆盖保留基础配置的 GPU、DDS 和 host 网络，挂载此工作树到 `/workspace/zkxs`，并以等待进程常驻。以下命令复用已有本地镜像。

```bash
cd /home/nvidia/zkxs-dev/vision
docker compose --project-directory "$PWD" -p zkxs-dev-vision \
  -f docker/vision/compose.yaml -f docker/vision/compose.dev.yaml \
  up -d --no-build --pull never vision
```

开发实例为 `zkxs-dev-vision-vision-1`。容器启动目录包含 `model/`，`COLCON_DEFAULTS_FILE` 指向本分支的 `docker/vision/colcon-defaults.yaml`。视觉应用通过 ROS 2 订阅图像，不在此分支引入相机驱动源码。

## 与 robot_core 合用

两个分支的文件都进入同一工作树后，从仓库根目录执行。两个服务均默认使用宿主网络，联调时使用相同的 ROS 域。

```bash
docker compose --project-directory . -p zkxs \
  -f docker/robot_core/compose.yaml -f docker/vision/compose.yaml config --quiet
docker compose --project-directory . -p zkxs \
  -f docker/robot_core/compose.yaml -f docker/vision/compose.yaml build
```

## NX 运行验证

在 L4T 36.4.3、Docker 27.5.1、Compose 2.32.4、NVIDIA Container Toolkit 1.20.2 的 NX 上原生构建了 `linux/arm64` 镜像，16 个 NVIDIA 软件包均通过完整 SHA-256 校验。容器以非 root 用户运行，ROS 2 Jazzy、`cv_bridge`、`image_transport`、`vision_msgs` 和 Python 3.12 的 `CvBridge` 导入通过。一次性 C++ 检查成功编译链接 CUDA、TensorRT、插件及 ONNX parser，识别 1 个 GPU，完成 CUDA 分配、清零和同步，并创建 TensorRT 10.3.0 Runtime。未加载模型，未测模型推理或相机取流。
