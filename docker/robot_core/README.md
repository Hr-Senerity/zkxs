# robot_core 容器环境

目标为 Jetson Orin NX，容器使用 ARM64 Ubuntu 24.04 和 ROS 2 Jazzy。镜像提供系统库、`robot_localization`、Fast DDS、Python 串口库及 `v4l-utils`。独立开发 Compose 默认运行等待进程，可用 `exec robot_core bash` 进入容器。

## 部署选型与启动

联合部署先核对 [docker/aether.env](../aether.env)。Core 与 Vision 必须使用同一检出、车号和五项选型。[公共硬件表](../../model/common/aether_device_launch/config/hardware.yaml) 由宿主预检和两端启动入口共同读取。旧 Track 配置缺少新增字段时使用下列默认值。显式空值、未登记型号或不兼容组合会阻止部署。

```ini
AETHER_VEHICLE_TYPE=track
AETHER_LIDAR_MODEL=rs_airy
AETHER_IMU_MODEL=rs_airy
AETHER_CAMERA_MODEL=orbbec_gemini_345lg
AETHER_COMPUTE_MODEL=orin_nx
```

Track 的 `AETHER_CAMERA_MODEL` 在 Core 和 Vision 中必须一致。345Lg 默认采集 640×480 深度，336L 选 `orbbec_gemini_336l`，采集 640×360 深度。无需复制配置文件或修改 PID。换型前核对原序列号与 USB 端口限制，停止预览和识别，按完整部署流程重新预检、部署及启动。手动启动 [Track 相机](../../model/launch/track_launch/README.md#orbbec-camera)后核对设备 PID、实际帧和对齐结果。配置预检不验证实物。详见[驱动档位和回退边界](../../model/drivers/orbbec_drive/README.md)。

正式部署前为两款雷达手填 `AETHER_LIDAR_HOST_INTERFACE`，仅旧 `AETHER_AIRY_HOST_INTERFACE` 不再生效。定位 IMU 与所选雷达使用同一驱动。默认两项均为 `rs_airy`，换装须同时选 `livox_mid360s`，按 [Track 说明](../../model/launch/track_launch/README.md) 指定独立有线专口并完整部署。底盘 IMU 仍独立发布。设备停用在 [startup.yaml](../../model/launch/track_launch/robot_core/config/startup.yaml) 设为 `disabled`。网关的 `hardware` 只反映部署选型，运行状态看设备诊断，运动模式看 SDK 反馈。相机禁用时仍可提供雷达点云，雷达禁用时仍可提供相机深度。Vision 的功能列表受车型与主控许可、外参和可用输入共同约束。详见 [Track 启动入口](../../model/launch/track_launch/README.md)。

[RANGER MINI 3.0](../../model/launch/ranger_mini_launch/README.md) 使用 `AETHER_VEHICLE_TYPE=ranger_mini`，与上表相同的 Airy 和内置 IMU。仅登记 Orin NX，未配置相机安装外参，相机停用。松灵底盘入口为 `ranger_mini.launch.py`，按硬件表加载 `ranger_mini_sdk`。默认只读，检查 `can1` 和 gs_usb，七项业务配置与 Track 对齐。CAN 只读期间 Nav2 及整组业务无法启动，点云预览独立可用。Track 的串口检查和 MID-360S 换装步骤不适用于 MINI。

### 相机部署预检与 VIC

完整部署读取 Compose 解析后的 `AETHER_COMPUTE_MODEL=orin_nx` 和车型配置。仅在 Jetson R36 后端、Orbbec 启动策略为 `manual` 或 `auto`、`enable_nv12_pool=true` 时需要 VIC。初始关闭彩色流仍会触发驱动的编译检查。禁用相机、关闭池或选择其他主控均不会触发补装。其他主控能否部署仍由硬件表决定。

- `sudo bash scripts/deploy.sh --check` 检查 NV12 6/8 槽、全尺寸 YUYV、启用对齐时的 HW D2C、共享目录及两端用户。检查 Jetson 头文件和 NvBuf 库，缺开发包时从本地 APT 索引查找与已装 `nvidia-l4t-multimedia` 完整版本相同的开发包并模拟安装。该命令不刷新索引、不安装软件。
- 完整部署时若缺头文件，脚本按需刷新 APT 索引。模拟事务通过后补装同版 `nvidia-l4t-jetson-multimedia-api`。无匹配版本、缺运行库、需删除或替换现有包时中止。增量 `--update` 不补装。
- 补装后重新解析挂载。旧 Core 缺少开发挂载时使用临时构建容器，构建检查 `aether_nv12_frame` 与 `orbbec_camera` 均为 `USE_NV_VIC=ON`。按完整部署流程重建服务后再核对相机与 Vision 实际收帧。

## Jetson 开发容器

以下独立等待容器供首次构建使用。联合部署的日常常驻由 [双容器 systemd 单元](../aether.service)统一管理。使用同一工作树切换启动方式时，先停止独立实例。

单独调试 Core 时，在 NX 以开发用户检出目标分支，例如 `future/robot_core`，并核对提交及工作区差分。下文假设检出目录为 `/home/nvidia/Aether_OS`。工作树需可由容器的 UID/GID `1000:1000` 写入。开发覆盖将当前检出目录绑定到 `/workspace/aether`，从该目录查找 `model/` 和 Core 的 colcon 模板。DDS 和设备映射沿用基础配置。

使用独立的 USB 投影目录和 Compose 项目，便于同时保留其他实例。以下命令假定已有 Jetson 本地镜像，并使用独立的 USB 投影定时器。

```bash
cd /home/nvidia/Aether_OS
export ROBOT_USB_DEV_DIR=/dev/aether-robot-core-dev-worktree
export ROBOT_CORE_IMAGE=aether/robot_core:jazzy-arm64-usb-check
sudo install -D -m 0644 docker/robot_core/deploy/project-usb-devices.sh \
  /run/aether-dev-robot-core/project-usb-devices.sh
sudo env ROBOT_USB_DEV_DIR="$ROBOT_USB_DEV_DIR" \
  bash /run/aether-dev-robot-core/project-usb-devices.sh
sudo systemd-run --unit=aether-dev-robot-core-usb --property=StartLimitIntervalSec=0 \
  --on-active=1s --on-unit-inactive=1s --timer-property=AccuracySec=250ms \
  --setenv=ROBOT_USB_DEV_DIR="$ROBOT_USB_DEV_DIR" \
  /bin/bash /run/aether-dev-robot-core/project-usb-devices.sh
source docker/deploy-compose.sh
camera_overlay | docker compose --project-directory "$PWD" --env-file docker/aether.env -p aether-dev-robot-core \
  -f docker/robot_core/compose.yaml -f docker/robot_core/compose.dev.yaml \
  -f - up -d --no-build --pull never robot_core
```

开发实例为 `aether-dev-robot-core-robot_core-1`。已存在且运行的开发 USB 定时器可继续使用。独立投影目录和临时定时器在 Jetson 重启后需要重新建立。

### Core 一次构建

OrbbecSDK_ROS2（导入基线 ffba347）和 [MOLA](#mola-运行与隔离验收) 直接随 Aether OS 检出。厂商 SDK、模型和符号链接必须完整保留。Nav2 仍是固定提交的官方子模块，在宿主检出后执行 `git submodule update --init --recursive -- model/planning/navigation2`。

从旧版升级或常规构建，优先在开发容器里执行 `cd /workspace/aether && bash scripts/build-workspace.sh robot_core`。公共启动包已由 `model/drivers/aether_device_launch` 移至 `model/common/aether_device_launch`，脚本会识别旧 CMake 路径并处理该包缓存。Vision 也要使用自己的构建入口重新构建。下列裸 colcon 示例仅用于已确认缓存路径正确的新环境。

在 Core 容器的新 shell 里使用以下入口。不要预先加载旧工作区。手动和部署共用 [包选择](colcon-defaults.yaml) 与 [分包参数](core-package-options.cmake)，同一输出目录一次只运行一个构建。

```bash
cd /workspace/aether
source /opt/ros/jazzy/setup.bash
export COLCON_DEFAULTS_FILE="$PWD/docker/robot_core/colcon-defaults.yaml"
export MAKEFLAGS=-j4 CMAKE_BUILD_PARALLEL_LEVEL=4
colcon build
```

部署用 `bash scripts/build-workspace.sh robot_core`，也只调用一次 colcon。脚本加构建锁，跟踪系统包及构建配置变化，并核查安装文件。两角色均由各自的 colcon 模板默认并行构建最多 4 个包，每包最多 4 路编译。在容器内调用构建脚本时可显式设置 `COLCON_PARALLEL_WORKERS` 覆盖包并发数。Core 产物位于 `build/robot_core`、`install/robot_core` 和 `log/robot_core`。Vision 使用独立模板和产物。Core 与 Vision 的 colcon 模板均默认使用 `Release`，原 `RelWithDebInfo` 参数保留为注释。MOLA 沿用模板的构建类型，具体优化参数由工具链和上游目标决定。分包脚本只关闭随 MOLA 维护的 `mp2p_icp` 测试、Python 和应用。网关首次构建仍需能获取 Cargo.lock 所列依赖或提供离线源。镜像检查继续要求源码版 Nav2 和 APT 提供的 MOLA 系统库。

**已有统一构建缓存。** 若直接手动复用旧输出，首次请将上面的构建命令改为 `colcon build --cmake-clean-cache`，清除旧的 MOLA 编译参数。后续可恢复 `colcon build`。部署脚本按系统包清单、Core colcon 模板和分包脚本的输入哈希检测变化，自动追加 `--cmake-clean-cache`。

### 从旧分离构建升级

1. 先在旧检出用 `git submodule foreach --recursive 'git status --short'` 核对本地修改，另存修改、配置和运行数据。推荐使用新的 Linux 检出，防止旧子模块的 .git 文件和普通目录混杂。部署预检会拦截残留子仓和损坏的 ARM64 SDK 链接。
2. 在切换窗口停旧实例，使用新检出和空的 Core 输出目录执行完整部署。宿主预检（含 `--check`）和容器构建脚本发现 `build/robot_core/_mola_build` 或 `_p1_orbbec` 时直接阻断，失效软链接同样处理。不会搬迁、清除旧 build、install 或已有备份。仅删除标志无法使原 CMake 缓存和安装链接有效。
3. 统一构建后可增量编译。脚本沿用 `build/robot_core/_mola-build.lock` 串行构建，系统库或编译选项变化后刷新缓存。直接手动 `colcon build` 不持锁，也不做上述旧布局检查，请从干净目录开始，勿与脚本并发。回退时使用对应历史版本另行构建。

## MOLA 运行与隔离验收

上游导入版本见 [定位源码](../../model/localization/README.md)。`model/localization/mola/external/` 包含 mola_common 0.7.0、mola_imu_preintegration 3.1.0 和 mp2p_icp 3.2.0。metric maps 与 mp2p 各自保留 robin-map bd14e68，更新时要核对两处。imgui、implot 随可视化包维护。Bridge、近场导航及 GICP 调参改动已在源码中，不再下载 MOLA 源码或重放补丁。[镜像](Dockerfile) 仍提供 libevent、Boost、MRPT、GTSAM 等二进制依赖。

只有 `lidar_odometry/deskewed_scan` 使用事件发布；其积压队列最多保留两帧，另可有一帧正在发送。队列溢出丢弃最旧待发帧，`/diagnostics` 中的 `<bridge>/deskewed_scan` 报告队列深度、溢出丢弃及发布错误累计值。

```bash
source /opt/ros/jazzy/setup.bash
source install/robot_core/local_setup.bash
ros2 launch track_launch mola.launch.py
```

独立 MOLA 入口默认待命，勿与 Task 已托管的同名进程并行。Nav2 保持暂停，直至收到当前坐标基准下的新配准扫描、可用的 TF 链及匹配栅格。Smoother 可以在只有轮里程计时提前提供预测输出，单独看到 TF 不能判定 LiDAR 已完成配准。

### 隔离验收入口

测试域须与车载业务域不同。下列入口各在一个配置相同环境的 shell 中运行。为栅格的 `map_root` 指定隔离测试目录，Nav2 在验证地图接收时省略 `map_file`，由独立栅格提供唯一的 `/map`。测试使用合成输入或离线录包，保持底盘驱动和速度仲裁输出链关闭。

```bash
export ROS_DOMAIN_ID=183
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch track_launch date_adapter.launch.py
ros2 launch track_launch mola.launch.py
ros2 launch track_launch mola_grid.launch.py params_file:=/tmp/isolated-grid.yaml
```

先订阅滤后点云、校正 IMU、MOLA 去畸变点云、`/tf` 和 `/map`。由测试输入提供带源时间戳的点云、IMU、`/odom`、`odom → base_link` 和 `base_link → lidar_link`。车端业务接入之前，通过 MOLA 运行时服务配置和启停建图模式，并通过独立栅格的 `save_map`、`load_map` 验证配对文件。建图时可开启关键帧记录，配对保存包含 `mola.simplemap`。车端配置将 MOLA 退出时的散文件输出置空。

地图接口验收可仅启动 Nav2 的两套代价地图，使用工作区 `nav2.yaml` 中已有的两个命名空间。检查全局静态层接收 `/map`，同时订阅局部层的 `costmap_updates` 观察障碍格。切换时先将 Nav2 测试节点置为 Inactive，再停 MOLA 扫描处理并加载地图，随后以对应地图的初始位姿重定位。收到切换后采集且配准成功的去畸变帧、该帧时间可查的 TF 链和目标版本栅格后，恢复代价地图。此流程核对地图与 TF 就绪顺序，任务拒绝和恢复由 Task 联验单独覆盖。

## 网络

`robot_core` 默认使用 `network_mode: host`。旧命令如另行指定 host 覆盖文件，请删除对应的额外 `-f` 参数，保留角色基础配置和需要的开发或部署覆盖。应用直接通过 NX 的接口、地址和路由通信。网关由应用选择监听地址和端口，端口与宿主进程共用。LAN 访问范围由应用监听配置和 NX 防火墙决定。独立开发容器默认使用域 `42` 和 Fast DDS UDPv4。正式双容器默认使用 mixed。开发电脑上的 RViz2 使用相同域，并需要局域网允许 DDS 发现和流量。

## Orbbec 设备权限与恢复

联合部署会在 Jetson 宿主安装并加载 `/etc/udev/rules.d/99-aether-usb.rules`。非集线器 USB 设备的总线节点由规则设为 `0660`，属组为 Core 的 `ROBOT_USB_SERIAL_GID`，默认是 `dialout`（20）。规则覆盖已插入和后续热插拔的设备。USB 串口和 V4L2 节点沿用宿主各自的设备权限。需要从多台相机中选择一台时，可在[车型相机配置](../../model/launch/track_launch/robot_core/config/devices/orbbec.yaml)设置 `serial_number`，相机 USB 授权不依赖此设置。独立 Compose 调试时，在宿主提供同等的 USB 总线节点授权。

Core 依车型 startup.yaml 启动设备，默认相机手动启动。调试相机时，在 core 容器内加载 `/workspace/aether/install/robot_core/setup.bash` 后，运行 `ros2 launch track_launch orbbec.launch.py`。独立入口使用 V4L2，保留 `/camera` 命名空间。子进程退出时独立入口最多重试两次，每次间隔两秒。用 Ctrl+C 停止独立入口。验证恢复时，订阅彩色和深度话题确认收到新帧。 [相机启动参数](../../model/launch/track_launch/README.md)

Fast DDS 在进程启动时从只读挂载的 `config/fastdds` 加载配置。正式部署的传输模式见下文。编辑已挂载的 XML 后重启相关 ROS 2 进程即可。切换传输模式需要按部署配置重建受影响的容器。

## USB 设备

普通程序直接使用 NX 当时分配的路径。宿主服务扫描并更新专用设备目录，典型刷新周期约 1 秒，插拔期间容器保持运行。设备卸载后，已经打开旧设备的应用需要关闭旧句柄，并在设备重新出现后打开当前路径。

| 宿主和容器使用相同的路径 | 范围 |
| --- | --- |
| `/dev/ttyUSB*`、`/dev/ttyACM*` | 已由 Linux 驱动识别的 USB 串口，可同时出现多个。 |
| `/dev/video*` | USB 托管的 V4L2 字符设备，包括能以 V4L2 打开的深度相机。 |
| `/dev/bus/usb/BBB/DDD` | USB 用户态工具使用的总线字符节点，含集线器和内置 USB 设备。设备号随重新枚举变化。 |
| `/dev/serial/by-id/`、`/dev/serial/by-path/`、`/dev/v4l/by-id/`、`/dev/v4l/by-path/` | 宿主 udev 已生成的链接，目标须为上述已映射的节点。 |

可选的 `ROBOT_STM32_BY_ID=/dev/serial/by-id/<设备链接>` 为有固定路径需求的调用提供 `/dev/robot-base`。也接受宿主创建的 `/dev/serial/by-path/...`。其他设备自动出现，无需逐台配置。Linux 缺少设备驱动或者 udev 没有生成某种链接时，容器也没有对应节点或链接。

专用目录 `/dev/aether-robot-core-dev` 在宿主 devtmpfs 上硬链接设备，保留其所有者、模式和 ACL。容器把该目录只读挂到 `/dev`，独立开发使用 UID/GID `1000:1000`，联合部署使用部署用户的 UID/GID，并补充 NX 的 `dialout`、`video`、`plugdev` 组。设备 cgroup 允许 USB 串口、V4L2 和 USB 总线的动态次设备号读写。能否打开节点仍受宿主设备权限限制。需要 USB 控制或写访问时，按设备用途在宿主配置 udev 权限，并核对 UID/GID 或 ACL。改变同一设备节点的权限会反映到容器。变更容器补充组需一次重建。

容器维持非特权、无附加 capabilities 和 `no-new-privileges`。投影除 USB 与基础节点外，只增列已有的 `nvmap`、`host1x-fence`、`dri/renderD128`、`nvgpu/igpu0/ctrl`、`v4l2-nvenc` 字符设备。Orin NX 上 VIC 转换需要读写 `/dev/nvgpu/igpu0/ctrl`，新增设备规则后需重新部署并重建 Core 容器。宿主磁盘、板载串口和 CSI 节点不在其中。每个独立部署使用自己的目录及 PTY 实例，`/dev/shm` 由容器使用专用 tmpfs。交互终端使用 `docker compose exec`，启动一次性任务时用 `run -T`。

联合部署及其 systemd 启动使用 `docker/deploy-compose.sh` 的 `deployment_overlay`，独立开发使用 `camera_overlay`。按当前设备主次号逐个放行 rw，追加 render 节点的非零组号，避免在只读 /dev 下创建节点。宿主存在相应目录时，将 `/usr/src/jetson_multimedia_api/include`、`/usr/lib/aarch64-linux-gnu/nvidia` 和 `/usr/lib/aarch64-linux-gnu/libv4l/plugins/nv` 分别只读挂到原路径，以保留插件相对链接。NVIDIA 库再只读挂至 `/opt/aether-jetson`，由网关目标的 DT_RPATH 解析间接依赖，不覆盖容器全局 LD_LIBRARY_PATH。变更挂载、设备存在性、权限或组后需重新核验并完整部署。须另行实测 NVENC 和 VIC。Track 的媒体开关见 `robot_core/config/function/business.yaml`，彩色池开关和套接字见车型 `robot_core/config/devices/orbbec.yaml`。默认使用 1280×720、30 fps YUYV，经 VIC 写入 6 槽 NV12 共享池。

Gemini 345Lg 手动回退时，在车型配置中同时设置 `color_format: "MJPG"`、`enable_nv12_pool: false` 和 `align_mode: "SW"`。保持 `align_target_stream: "COLOR"`、`frame_aggregate_mode: "full_frame"`、`enable_frame_sync: true` 和 `depth_registration: true`。此档依靠 SDK 软件对齐，沿用硬件对齐会导致同像素取深度错误。确保两端已加载同一份车型配置，再重启相机、Vision 和网关。Vision 默认读 raw，可显式指定 `color_input:=mjpg`。网关不再提供 HEVC 或同帧识别预览，也不自动切换为 JPEG。详见[相机回退步骤](../../model/drivers/orbbec_drive/README.md)。

联合部署时 Core 和 Vision 使用相同非 root UID:GID。宿主 `/run/aether-camera`（0700）只允许该用户访问，Core 可创建 `nv12.sock`，Vision 只读挂载目录并作为客户端连接。手动运行联合容器和开机运行共用此配置。单独开发容器不加入正式套接字目录，隔离联调使用独立目录并保持相同权限。

## 联合开机与独立调试

在本分支仓库根目录先执行 [`sudo bash scripts/deploy.sh`](../../scripts/deploy.sh) 完成构建并安装 `aether.service`、USB 投影服务与定时器。旧部署首次切换运行入口须完整部署，`--update` 会检查已安装的脚本和服务单元。部署成功后执行 [`sudo bash scripts/start.sh`](../../scripts/start.sh) 启动双容器。systemd 直接调用安装到 `/opt/aether/scripts/start.sh` 的内部运行入口。

首次切换设备核验规则需完整部署一次，旧收据不能直接用于启动或增量更新。此后若重启只改变 Jetson 字符设备的主次号，无参数启动会按固定路径、内核 `DEVNAME` 和只读投影硬链接复核，重新生成精确的读写规则。仅 `/dev/v4l2-nvenc` 接受 `1:3` 且 `DEVNAME=null` 的固定占位。USB 规则保持原样。已停止且设备规则过时的容器会单独重建，沿用已有镜像和编译产物。若受影响的容器正在运行，启动会拒绝中断它。请先安全停稳、结束任务并释放控制权，再用 `--stop` 停机后无参数启动。`--reload` 不替换容器，无法修复过时的设备规则。

日常重载用 `sudo bash scripts/start.sh --reload robot_core|vision|all`（末尾三选一）。此操作只重启指定的现有容器。部署或 `--update` 成功后执行无参数 `start.sh`。切换车型、专口或部署设置须完整部署，失败后修复并重跑完整部署。停稳、结束任务并释放控制权后执行 `sudo bash scripts/start.sh --stop`，先停 Vision 再停 Core，保留开机自启。旧主机上已安装的单 Core 自启单元不会自动卸载。若存在冲突，请在维护窗口停用旧自启并核对原实例退出，再切换联合服务。独立开发继续使用本目录的 `compose.yaml` 与 `compose.dev.yaml`。隔离验证须使用独立的 Compose 项目、设备投影目录、域和端口，不与在线服务争用设备。

如 NX 无法直达 Docker Hub，可在构建前设置已经验证的 Jazzy ARM64 基础镜像来源。Ubuntu Noble ARM64 和 ROS Noble 官方 apt 源已在该 NX 验证。

```bash
export ROS_BASE_IMAGE=docker.m.daocloud.io/library/ros:jazzy-ros-base-noble@sha256:00b8d47a6e6384a2834e3d01fa87ae767876543baa574f2d64a75c04ea33c698
```

## 与 vision 联调

整车联调使用上面的联合部署入口，两个角色共用部署用户、摄像头套接字目录和 DDS 配置。仅叠加两份基础 Compose 会启动等待进程，缺少源码和相机共享目录，不能用于验收。以下命令在 NX 宿主机检查默认项目下的两个运行容器。自定义项目名时替换容器名称。

```bash
for c in aether-robot_core-1 aether-vision-1; do
  sudo docker exec "$c" printenv AETHER_VEHICLE_ID AETHER_VEHICLE_TYPE \
    AETHER_LIDAR_MODEL AETHER_IMU_MODEL AETHER_CAMERA_MODEL AETHER_COMPUTE_MODEL \
    ROS_DOMAIN_ID AETHER_DDS_MODE FASTRTPS_DEFAULT_PROFILES_FILE
done
```

## 部署时选择 Fast DDS 传输

Jetson 正式部署默认使用 `AETHER_DDS_MODE=mixed`，让 `robot_core` 与 `vision` 共用宿主 IPC、`/dev/shm` 和 SHM + UDPv4 配置。同机通信可使用 SHM，跨机 DDS 仍可使用 UDPv4。在 `docker/aether.env` 设置 `AETHER_DDS_MODE=udp` 后执行完整部署，可切回 UDPv4。

首次从含此改动的检出运行 `sudo bash scripts/deploy.sh --check`，再执行 `sudo bash scripts/deploy.sh` 安装运行脚本、Compose 覆盖及 XML。执行 `sudo bash scripts/start.sh` 将模式应用到两个服务。在维护窗口使用 `sudo bash scripts/start.sh` 应用安装后的配置，Compose 会重建受影响的容器。systemd 开机启动与 `scripts/start.sh --reload` 都读取此设置。若增量更新发现运行文件缺失或与工作区不一致，先执行完整部署。自定义 `AETHER_FASTDDS_CONFIG_DIR` 时，该目录需包含相应的 `profiles.xml` 或 `shm/profiles.xml`。

## Foxglove 只读调试

Core 工作区通过 colcon 构建[仓库维护的只读 Bridge](../../model/utils/foxglove_bridge/README.md)。默认关闭，整车启动、Task、车型配置和容器重启均不会拉起它。只在可信 NX 上使用，宿主及共享 host 网络的本地进程也能连接回环端口。

从旧镜像迁移时，`sudo bash scripts/deploy.sh --check` 会提示缺少 `org.aether.foxglove.source=colcon-v1`。在维护窗口按提示执行 `sudo bash scripts/deploy.sh --build-images robot_core`，完成后执行 `sudo bash scripts/start.sh`。仅修改 Bridge 源码或配套 SDK 时，停止调试进程，再按常规流程更新 Core 工作区即可。请保留完整的 `vendor/` 目录，预检会核对 ARM64 归档的 SHA-256。

在 NX 的部署检出目录手动执行。脚本只操作已部署且运行中的单个 Core，不会拉起容器。在独立开发容器内也可直接执行 `bash /workspace/aether/scripts/foxglove.sh start`。

```bash
sudo bash scripts/foxglove.sh status
sudo bash scripts/foxglove.sh start
```

在 Windows 另开一个终端，替换用户名和 NX 主机名后建立隧道。Foxglove 客户端选择 Foxglove WebSocket 连接 `ws://127.0.0.1:18765`。客户端需支持 `foxglove.sdk.v1` 子协议，仅提供 `foxglove.websocket.v1` 时握手会返回 HTTP 400。NX 仅监听 `127.0.0.1:8765`，无需开通局域网端口。

```powershell
ssh -N -o ExitOnForwardFailure=yes -L 127.0.0.1:18765:127.0.0.1:8765 nvidia@NX
```

退出时断开客户端，按 Ctrl+C 关闭隧道，再在 NX 执行 `sudo bash scripts/foxglove.sh stop`。重复启动返回同一个 PID，端口已被其他程序占用时拒绝启动。故障日志在 Core 容器内的 `/tmp/aether-foxglove-<UID>/bridge.log`。

复用 Core 的 ROS 域、Fast DDS 配置和已构建消息。仅允许按需订阅下列完整名称及查看相应连接图。禁用客户端发布、服务、参数读写及订阅、资产访问、远程访问、系统信息、转码和额外点云压缩通道。

- 相机仅 `/camera/color/image_raw/compressed`，由相机驱动提供。无 RGB 原图、深度、相机点云或原始雷达。
- 雷达和定位包括 `/lidar/points_filtered`、`/lidar_odometry/deskewed_scan_points`、`/lidar/imu`、`/state_estimation/pose`。
- 里程计、地图和诊断包括 `/odom`、`/track_sdk/imu`、`/map`、`/tf`、`/tf_static`、`/diagnostics`。
- Nav2 仅 `/plan`、`/local_plan`、`/global_costmap/costmap`、`/local_costmap/costmap`。

镜像提供通用编译和 ROS 依赖。Bridge 使用仓库内的消息定义解析器、只读实现和配套 SDK，编译时无需在线获取 Foxglove 软件包、源码或 SDK。启动脚本核对构建标识、程序及两份私有动态库的摘要和实际加载路径。缺件或不一致时请重建工作区。话题全名区分大小写，客户端断开后无需等待新数据即可释放订阅。SHM 只描述车内 DDS 传输，调试读取仍有序列化与网络开销。

## NX 实测

L4T 36.4.3、Docker 27.5.1、Compose 2.32.4。复用在 NX 构建的 Jazzy ARM64 镜像。独立容器 `a9f7e233fe0627a4e3a7a78c9360d82c95ee9db7ec8a3f84d6640eda4c6e2e41` 的启动时间为 `2026-11-19T18:26:34.514086369Z`。宿主和容器共享相同网络命名空间及网卡列表。宿主通过回环地址直接访问容器监听端口。容器交互 PTY 和可写的私有 `/dev/shm` 可用。当时两角色的旧 host 覆盖合并通过 NX 原生 Compose 校验。当前两份基础配置已使用 host。

| 验证 | 结果 |
| --- | --- |
| Gemini 345Lg 拔出前 | 非 root 进程用宿主同名的 `/dev/video0` 读取 3 帧 `640×480 Z16 @ 15 fps`，并从 `/dev/bus/usb/001/010` 读取 18 字节 USB 描述符。 |
| 物理拔出，18:28:26 UTC | 宿主不再枚举相机，容器内原 V4L2 节点和 USB 总线节点均消失。 |
| 物理插回，18:29:13 UTC | 容器用宿主当前的 `/dev/video0` 和新的 `/dev/bus/usb/001/011` 恢复深度取帧与描述符读取。3 帧均含有效深度。 |

各阶段容器 ID 和启动时间一致。NX 当时没有枚举出 `ttyUSB*` 或 `ttyACM*`，因此多串口并行、串口读写和 `/dev/robot-base` 的实物测试待有设备时完成。相机验证覆盖重新打开节点，长期运行的 ROS 2 相机驱动及需 USB 总线写权限的 SDK 需分别验证。

混合 DDS 在部署预检、启动及重载前检查宿主 `/dev/shm`。每个参与者按 64 MiB 传输段加 4 MiB 管理开销估算，另留 64 MiB 公共余量。默认 16 个参与者共需 1152 MiB。增加传感器、导航或监视进程时，按峰值并发数调整 `AETHER_DDS_SHM_PARTICIPANTS`。重复启动时仅抵扣本项目 Core、Vision 进程持锁的活动段已分配空间，检测到的活动段数量超过计划时按实际数量计算。无法核实归属时按剩余空间检查。空间不足时可设置 `AETHER_DDS_MODE=udp` 并重跑部署预检。首次更新启动脚本和预检文件需完整部署，不能仅更新源码。

在宿主机用 `python3 scripts/check-dds-host.py` 分别采集启动前、并发运行中和退出后的快照。
`fastdds_shm` 统计当前版本的共享段文件、实际分配字节和宿主剩余容量。段文件可能残留或来自其他应用，
不能直接作为在线参与者数。每段的元数据、端口和其他应用也占空间，预检预算只覆盖估算的载荷。
