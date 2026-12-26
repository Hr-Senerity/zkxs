# Aether OS · Vision 容器部署与验证

Vision 在 Jetson Orin NX 上运行 ROS 2 Jazzy。Core 持有相机和底盘，Vision 负责 AprilTag 对正停车与 QR 定距跟随。**容器启动后待命，功能需显式启用。** 下文的宿主命令均从同一份完整仓库 `Aether_OS` 的根目录执行。

**2026-12-25 静态验收**　Orin NX 重新部署后 Core 68 包、Vision 7 包冷构建通过，重启后两个容器运行。Windows Aether Pilot 已从 0.0.101 覆盖升级至 0.0.102。测试车号沿用 `zkxs-test`，底盘、雷达与相机均为手动待命。此次未测传感器、预览、视觉动作或急停。后续车端增量构建与双容器重启通过，Windows 覆盖安装测试版 0.0.103 后已验证原配对、权限刷新和空地图提示。该轮仍未启动相机或执行视觉任务。随后四仓合入完成，未重新发布或部署。以上记录不能证明新配套整车已通过视觉验收。

## 联合部署

宿主使用 Jetson Linux R36、Ubuntu 22.04、Docker Engine、Compose v2.24.4 或更新版本、NVIDIA Container Toolkit 和已注册的 `nvidia` runtime。镜像为 `linux/arm64`、Ubuntu 24.04。升级 JetPack/L4T 后需重新核对宿主驱动和容器库。

先核对 [docker/aether.env](../aether.env) 的车辆身份 `AETHER_VEHICLE_ID`、网络和以下五个选型字段。Core 与 Vision 使用相同的选型、车辆 ID、ROS 域和工作树。保留现场配置，不要把示例整份覆盖到现场文件。

| 部署字段 | 当前值 | 作用 |
| --- | --- | --- |
| `AETHER_VEHICLE_TYPE` | `track` | 选择 `track_launch`、track 履带底盘、安装外参与车型视觉许可 |
| `AETHER_LIDAR_MODEL` | `rs_airy` | 默认 Airy，也可与 IMU 同选 `livox_mid360s` |
| `AETHER_IMU_MODEL` | `rs_airy` | 与雷达同型号的内置定位 IMU，独立于底盘 IMU |
| `AETHER_CAMERA_MODEL` | `orbbec_gemini_345lg` | Gemini 345Lg 驱动、彩色与深度配置 |
| `AETHER_COMPUTE_MODEL` | `orin_nx` | Jetson R36 后端、输入格式、HEVC 与平台视觉许可 |

上表为 Track 默认示例。Track 换用 Gemini 336L 时，两容器统一选择 `AETHER_CAMERA_MODEL=orbbec_gemini_336l`。深度采集分辨率随型号改变，Vision 继续消费已与彩色同格的深度和对应 CameraInfo，不再缩放或套用 345Lg 的修正。见[采集档位与检查](../../model/drivers/orbbec_drive/README.md)。

部署前须将 `AETHER_LIDAR_HOST_INTERFACE` 填为现场雷达专口，Airy 与 MID-360S 均要求填写。新设备示例车号 `aether-001` 不能覆盖既有车辆身份。[MINI](../../model/launch/ranger_mini_launch/README.md) 两端均选 `ranger_mini`，仅支持 Airy 及其 IMU 与 Orin NX。相机型号保留为配置标识，启动策略为 disabled，因为没有相机安装外参，车型许可为 `[1, 2]`，运行时可用功能为空，不启用识别或深度订阅。旧 Track 配置缺少新增的四个型号字段时沿用上表默认值。显式空值、未知型号和不兼容组合会被拒绝。车型由[车型注册表](../../model/launch/aether_vehicle_selection/package.xml)解析，适配和兼容性由[公共硬件表](../../model/common/aether_device_launch/config/hardware.yaml)及[选型校验](../../scripts/vehicle_config.py)确定。部署字段不授予控制权，Aether Pilot 按网关实际能力显示功能。

```bash
sudo bash scripts/deploy.sh --check
```

预检通过后，在允许更新现场服务的窗口依次执行以下两步。第一步准备部署环境并编译两个角色，第二步通过 `aether.service` 启动或核对服务。按需检查日志。

```bash
sudo bash scripts/deploy.sh
sudo bash scripts/start.sh
sudo systemctl status aether.service --no-pager
sudo docker logs --tail 80 aether-vision-1
```

- 容器名示例按默认项目名 `aether`。如预检提示镜像输入已变，按提示用 `sudo bash scripts/deploy.sh --build-images vision` 或指定的其他目标替代普通部署步骤。此命令仍执行部署流程。变更选型或部署文件后重新预检并完整部署。`--update` 同样解析当前模板并与已安装环境核对，仅用于已有完整部署且通过一致性检查的更新。
- [正式编排](../compose.deploy.yaml)挂载工作树至 `/workspace/aether`，使用部署用户的 UID/GID，Vision 只读挂载 `/run/aether-camera`，不直接映射相机 USB。[启动脚本](../run-launch.sh)加载 `install/vision/setup.bash`，按车型解析并启动 [vision/vision.launch.py](../../model/launch/track_launch/vision/vision.launch.py)。正式实例已启动时勿重复 launch。仅重载已编译的 Vision 可用 `sudo bash scripts/start.sh --reload vision`，会中断当前功能。
- 两角色使用宿主网络，默认 `ROS_DOMAIN_ID=42`。正式部署默认 `AETHER_DDS_MODE=mixed`，叠加 [SHM 配置](../compose.dds-shm.yaml)，使用宿主 IPC、`/dev/shm` 和 `config/fastdds/shm/profiles.xml`。`udp` 模式及单独基础 Compose 使用 `config/fastdds/profiles.xml`。自定义 `AETHER_FASTDDS_CONFIG_DIR` 时应指向两端可见、具备相应 XML 的目录。DDS 共享内存与相机 DMA-BUF 共享是两套机制。

### 相机启动与待命核对

[Track 启动策略](../../model/launch/track_launch/robot_core/config/startup.yaml)默认 `sensor_kit: auto`、`orbbec: manual`。在默认项目下，确认相机尚未运行且启动策略为手动后，在 Core 中启动相机并保持该终端运行。`auto` 已随 Core 启动，`disabled` 禁止启动。

```bash
sudo docker exec -it aether-robot_core-1 bash -c '
  cd /workspace/aether && source /opt/ros/jazzy/setup.bash &&
  source install/robot_core/setup.bash && exec ros2 launch track_launch orbbec.launch.py'
```

在另一终端读取状态。命令只观察端点，不发送启停或速度。

```bash
sudo docker exec aether-vision-1 bash -c '
  cd /workspace/aether && source /opt/ros/jazzy/setup.bash &&
  source install/vision/setup.bash && ros2 topic echo --once /vision/control/status'
```

待命时应看到 `STOPPED` 和 `available_vision_ids`。手动相机尚未出图时仍可能列出功能。Gateway 的 `vision_control` 表示端点能力可用，`available_vision_ids` 反映通过配置检查的功能。实际运行还需新鲜图像、内参、TF、有效解算和 Task 授权。

## 功能许可与运动边界

[车型](../../model/launch/track_launch/vision/config/capabilities.yaml)的 `vision.allowed_features` 与[平台](../../model/common/aether_device_launch/config/hardware.yaml)的 `compute.orin_nx.allowed_features` 当前均为 `[1, 2]`。入口取两份名单与已实现 ID 的交集，再检查彩色、外参、深度条件和[算法参数](../../model/vision/aether_vision_control/config/)。节点按最终有效列表复核启动命令。

| ID | 默认参数与行为 | 启用条件 |
| --- | --- | --- |
| 1 | `tag36h11` 黑框外沿边长 0.05 m，不含白边。停车距离 0.60 m。到位且确认停稳后锁存零速，端点保持 `READY`。 | 边长大于 0 且不超过 2 m。可用四角 PnP，对正需可信法向。 |
| 2 | QR 边长 0 表示未知，跟随距离 0.60 m。到距零速，继续观察原码。 | 边长为 0 时必须配置同格深度。已知边长大于 0 且不超过 2 m 时可用 PnP。 |

- 目标距离范围为 0.25–3.0 m。任一名单为空即禁用全部。车型名单只接受 1–2147483647 的整数，未知 ID 不产生新功能。配置缺失或非法不得回退到全开放。许可和输入为只读启动参数，修改后核对两角色安装配置并重新加载。
- 禁用相机、关闭彩色、禁用 `sensor_kit` 或关闭相机 `publish_tf` 会使列表为空。仅取消深度配准时，默认列表缩至 `[1]`，节点不订阅或等待未配置的同格深度。运行中 QR 缺少必需深度时可有解码结果，但距离无效、速度为零。
- [控制节点](../../model/vision/aether_vision_control/src/vision_node.cpp)持续上报状态，仅在功能开启时订阅所选彩色输入、彩色内参和按需启用的对齐深度。停止后释放输入。Task 通过 `/vision/control/command` 互斥启停并管理授权。Vision 通过 `/vision/cmd_vel` 发布 `aether_velocity_arbiter/msg/AuthorizedTwist`，丢标时停车并等待原目标重锁。端点仅有 `STOPPED / READY / FAILED`，不报告独立的到位业务状态。

- **A8 授权**　Task 命令和 `/control/arbiter_status` 必须在 250 ms 时限内。仲裁来源为 VISION，`lease_epoch` 须等于命令的非零 `authorization_epoch`，底盘健康、反馈新鲜且无急停。首次需 `WAITING_FOR_COMMAND`，运行中也接受 `DRIVING`。Vision 不直接订阅 `/control/speed_authorization`。运行中失权、急停或反馈失效时停止发布，由仲裁器回零。
- **F33 输入锁定**　有效授权下无图像时每 50 ms 发零速。连续 3 秒无有效输入后释放图像订阅，`input_locked=true`，仍保持 READY 并持续发零。Pilot 收到 `vision.input_error_code=INPUT_TIMEOUT` 时应先停用、确认输入条件，再重新启用。恢复供图不会自动解锁。有效画面中没有目标不会触发断流锁定。

## 图像输入和预览

[相机配置](../../model/launch/track_launch/robot_core/config/devices/orbbec.yaml)默认使用 YUYV 1280×720、30 Hz，VIC 转换到六槽 NV12 池。`color_input` 可选范围取相机与平台输入的交集，关池后移除 `nv12`。

| 输入 | 数据路径 | 边界 |
| --- | --- | --- |
| `nv12` | `/camera/color/nv12/frame` 提供帧描述，`/run/aether-camera/nv12.sock` 传递 DMA-BUF | 开池时默认使用。Vision 工作线程按步幅将可见 Y 平面复制到复用的单帧灰度缓冲区（720p 为 900 KiB）。结束 CPU 访问并成功发送归还后再识别，任一步失败则丢帧。通过 `/vision/results/frame` 发布只读同帧结果。 |
| `raw` | `/camera/color/image_raw` | 关池后默认使用。 |
| `mjpg` | `/camera/color/image_raw/compressed` | 可显式选择。与 raw 一样，不发布上述 NV12 同帧结果。 |

**F31 持帧排查**　先查 Core 相机日志。出现 `NV12 pool degraded` 时记录 `quarantined`、`total`、`remaining`，出现 `NV12 pool exhausted` 时本代已无可用槽。提前归还缩短了持槽时间，归还前异常断开、同步失败或其他读者持槽超时仍可损失容量。单池不会自动回收隔离槽，停用再启视觉功能仅重置输入锁定，无法修复池耗尽。现场仍需联验识别与预览并发、异常退出和持帧开销。

深度取 `/camera/depth/image_raw`，内参取 `/camera/color/camera_info`。同格深度要求 Y16、与彩色同帧率、配准、帧同步、深度尺度、`COLOR` 目标和 `full_frame`。默认 HW 对齐后，336L 须同格直通，345Lg 的已验证偏差由驱动校正，Vision 不再缩放。345Lg 回退到 MJPG 采集时同时关闭 `enable_nv12_pool`，对齐改为 `SW`，保留同步和配准。

[Gateway 预览](../../model/connect/aether_vehicle_gateway/include/aether_vehicle_gateway/media_profiles.hpp)受[媒体总开关](../../model/launch/track_launch/robot_core/config/function/business.yaml)控制。`rgb_hevc` 与 `recognition_hevc` 需要彩色、NV12 和 HEVC 支持。识别预览复用视频并匹配同帧结果，打开预览不启动运动。[Gateway](../../model/connect/aether_vehicle_gateway/src/api.cpp) 仅在功能 RUNNING 且 `input_error_code` 为空时给识别档匹配结果。输入锁定时清除叠加，若仍有视频可供诊断，画面可能继续更新。关池后两个视频档位均停用。深度 `depth_low` 和点云 `cloud_low` 分别取决于相机深度与雷达能力，按网关实际档位订阅。

## 独立开发与编译

[基础 Compose](compose.yaml) 使用 `nvidia` runtime、宿主网络和只读 DDS 配置，镜像默认 UID/GID 为 `1000:1000`。基础服务默认进入 Bash，不挂载源码。[开发覆盖](compose.dev.yaml)将当前仓库挂载到 `/workspace/aether` 并以 `sleep infinity` 等待。两者均未提供正式部署的跨容器相机套接字挂载。

在独立开发机或已与正式环境分开的工作树上执行。保留旧构建产物，改名后使用干净的构建与安装目录，避免混载旧类型。确保 UID/GID 可写构建目录，避免与正式服务共享构建输出或在同一 ROS 域重复启动节点。脚本预检会检查独立开发实例。以下命令使用 Bash。

```bash
vision_dev() {
  docker compose --project-directory "$PWD" --env-file docker/aether.env \
    -p aether-dev-vision -f docker/vision/compose.yaml \
    -f docker/vision/compose.dev.yaml "$@"
}
vision_dev config --quiet
vision_dev build vision
vision_dev up -d --no-build --pull never vision
vision_dev exec vision bash scripts/build-workspace.sh vision
vision_dev exec vision bash
```

已有匹配镜像时可跳过 `build vision`。镜像构建不编译挂载的 ROS 工作树。[构建脚本](../../scripts/build-workspace.sh)使用 [colcon 模板](colcon-defaults.yaml)，默认并行 4 包、每包 4 路。可用 `vision_dev exec -e COLCON_PARALLEL_WORKERS=1 -e MAKEFLAGS=-j1 -e CMAKE_BUILD_PARALLEL_LEVEL=1 vision bash scripts/build-workspace.sh vision` 降低并发。产物位于 `build/vision`、`install/vision` 和 `log/vision`。

进入开发容器后，在独立 ROS 域手动检查入口。这里选用 raw 避免依赖宿主相机套接字，未提供模拟输入时只检查待命。

```bash
cd /workspace/aether
source /opt/ros/jazzy/setup.bash
source install/vision/setup.bash
export ROS_DOMAIN_ID=84 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch track_launch vision.launch.py color_input:=raw
```

结束 launch 并退出容器后，在原宿主 Bash 中执行 `vision_dev down`。独立 Compose 使用宿主网络，完整隔离测试请使用下节的断网环境。

### 本地隔离复核

自研 ROS 包使用 `aether_*`，Core、Vision 与调用方需配套重建。Vision 从 [interfaces](interfaces/aether_task_executor/CMakeLists.txt)生成与 [Core](../../model/connect/aether_task_executor/msg/) 配套的 `aether_task_executor/msg/VisionCommand` 和 `aether_task_executor/msg/VisionEndpoint`，不构建完整 Task、Nav2 或 MOLA。保留完整仓库布局，包括 `scripts/vehicle_config.py`、`model/common/aether_device_launch` 及其硬件表。不要混用不同版本的接口或在同一终端叠加两个角色的安装环境。

在单独的 Jazzy Noble 容器中运行，禁用外部网络、使用私有 IPC，不接入生产设备或控制域。使用空构建目录的可写源码副本，从仓库根目录执行。除 Jazzy 构建工具、PyYAML 和 [Dockerfile](Dockerfile) 中的 OpenCV、AprilTag、ZXing、cv_bridge、tf2 等依赖外，C++ 测试还需 `ros-jazzy-ament-cmake-gtest`。

```bash
source /opt/ros/jazzy/setup.bash
export AETHER_VEHICLE_TYPE=track ROS_DOMAIN_ID=84 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export COLCON_DEFAULTS_FILE="$PWD/docker/vision/colcon-defaults.yaml"
export CMAKE_BUILD_PARALLEL_LEVEL=3
colcon build --parallel-workers 2
source install/vision/setup.bash
python3 -B model/vision/aether_vision_control/test/vision_capabilities.py
python3 -B model/vision/aether_vision_control/test/vision_handoff.py
```

如需另跑 C++ 测试，从同一断网容器的仓库根目录另开 Bash 执行。

```bash
source /opt/ros/jazzy/setup.bash
export AETHER_VEHICLE_TYPE=track ROS_DOMAIN_ID=84 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export COLCON_DEFAULTS_FILE="$PWD/docker/vision/colcon-defaults.yaml" CMAKE_BUILD_PARALLEL_LEVEL=3
colcon build --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/vision/setup.bash
ctest --test-dir build/vision/aether_vision_control --output-on-failure
ctest --test-dir build/vision/aether_nv12_frame --output-on-failure
```

[ROS 整链夹具](../../model/vision/aether_vision_control/test/run_ros_isolation.sh)另需相同版本的完整 Core 安装和运行依赖。仅在独立环境中，从未加载任一角色的新 Bash 传入两个可读安装前缀。默认使用合成 RGB-D 与模拟底盘反馈，不能用于实车控制域。以下假设两个角色均按仓库模板构建。

```bash
bash model/vision/aether_vision_control/test/run_ros_isolation.sh \
  "$PWD/install/vision/setup.bash" "$PWD/install/robot_core/setup.bash"
```

## 运行库与历史验证

[镜像](Dockerfile)从 NVIDIA Jetson 仓库按 [SHA-256 清单](jetson-runtime.sha256)下载并校验 CUDA 12.6、TensorRT 10.3、ONNX parser 和 cuDLA 等依赖。C++ 编译按需使用 `-I"$CUDA_HOME/targets/aarch64-linux/include"`、`-L"$CUDA_HOME/targets/aarch64-linux/lib"` 和 `-lnvinfer -lnvinfer_plugin -lnvonnxparser -lcudart`。Jetson R36.4 对应 TensorRT Python 包依赖 Python 3.10，容器内 Noble 使用 Python 3.12，因此采用 C++ 运行库。镜像不含已验证的推理模型。

**迁移后独立验证。** Track 与 MINI 各 7 包从空目录构建通过。每种车型通过 9 项视觉单测与共享池测试，能力用例分别为 32 和 4 项。另验证 11 组交接检查以及 raw、MJPG 和模拟 NV12 输入，真实 DMA-BUF 与车辆运动待现场验收。

**历史业务 P0-16 本地审核（2026-12-20）。** 基于 `future/robot_core@34f92d6` 加本地改动，Vision 构建 7 包，断网容器实际 ROS 节点通过 29 项能力与拒绝路径检查。覆盖平台名单、禁用相机、无同格深度、已知 QR 边长、非法参数及只读限制。原 App 未修改。该轮未部署 NX，未做正式 Gateway、硬件编码、传感器与安装版 App 联验。装车后仍需检查手动相机启动、端点名单、预览订阅与重连快照。

**早期隔离验证。** 历史 Task 对照使用 `2c44995` 和合成输入。该版本号只描述当时的验证环境。

### 历史镜像源检查

[部署脚本](../../scripts/deploy.sh)在需要构建镜像时通过[镜像源解析](../../scripts/resolve_docker_sources.py)检查基础镜像。正式部署按现场预检结果选择镜像源。以下摘要为当时独立构建记录，不能保证当前镜像站可达。

NX 的 Docker Hub 直连失败时，已从 DaoCloud 核对以下两个索引摘要并完整拉取对应的 ARM64 基础镜像。Ubuntu Noble ARM64、ROS Noble 和 Jetson r36.4 软件源可访问。cuBLAS 大包通过 1 MiB HTTP Range 探测。锁定包的版本和 SHA-256 在目标机与 NVIDIA 索引核对，实际构建按清单执行完整下载和校验。

```bash
export ROS_BASE_IMAGE=docker.m.daocloud.io/library/ros:jazzy-ros-base-noble@sha256:00b8d47a6e6384a2834e3d01fa87ae767876543baa574f2d64a75c04ea33c698
export UBUNTU_BASE_IMAGE=docker.m.daocloud.io/library/ubuntu:24.04@sha256:73b999393d07f2bf65a40373778a44dc9a6d54ad7718d29247d8ff9413c4d6a8
```

### 历史 NX 运行验证

在 L4T 36.4.3、Docker 27.5.1、Compose 2.32.4、NVIDIA Container Toolkit 1.20.2 的 NX 上原生构建了 `linux/arm64` 镜像，16 个 NVIDIA 软件包均通过完整 SHA-256 校验。容器以非 root 用户运行，ROS 2 Jazzy、`cv_bridge`、`image_transport`、`vision_msgs` 和 Python 3.12 的 `CvBridge` 导入通过。一次性 C++ 检查成功编译链接 CUDA、TensorRT、插件及 ONNX parser，识别 1 个 GPU，完成 CUDA 分配、清零和同步，并创建 TensorRT 10.3.0 Runtime。未加载模型，未测模型推理或相机取流。
