# zkxs

履带机器人 V2 的开发仓库，覆盖 ROS 2 Jazzy 车载软件、STM32 底盘固件和联调配置。

```text
zkxs/
├─ docker/          双容器配置、USB 部署与一键部署脚本
├─ config/fastdds/  共享 DDS 配置
├─ docs/            架构、接口与联调记录
└─ model/
   ├─ drivers/       设备驱动
   ├─ common/        公共类型与工具
   ├─ control/       底盘控制
   ├─ localization/ 定位
   ├─ perception/   感知
   ├─ planning/      规划
   ├─ launch/        启动编排
   ├─ app/           应用入口
   ├─ version/       版本记录
   └─ ai-model/      AI 模型及其说明
```

`main` 为集成主分支。`dev/robot_core` 用于车载运行栈开发，`dev/vision` 用于视觉开发。两个开发分支从同一 `main` 基线开始。

## ROS 2 开发构建

每个容器的开发构建模板放在自己的 Docker 配置目录。构建 `robot_core` 前先初始化 [Orbbec 源码子模块](docker/robot_core/README.md)。在各自的开发容器中，从仓库根目录运行相应命令：

```bash
COLCON_DEFAULTS_FILE="$PWD/docker/robot_core/colcon-defaults.yaml" colcon build
COLCON_DEFAULTS_FILE="$PWD/docker/vision/colcon-defaults.yaml" colcon build
```

两份模板都从 `model/` 发现 ROS 包。各模板通过 `packages-up-to` 选择自己的 bringup 入口及其 `package.xml` 声明的工作区依赖。当前 `robot_core` 的选择包括 `zkxs_robot_core_bringup`、`orbbec_camera` 和 `orbbec_camera_msgs`，`vision` 的选择是 `zkxs_vision_bringup`。上游 `orbbec_description` 保留在子模块中，需要其描述资源时可单独选择。开发环境启用 `symlink-install`，CMake 默认使用 `RelWithDebInfo`，两个构建分别写入各自的 `build/`、`install/` 和 `log/` 子目录。

## Jetson 双容器部署

在已安装 Docker Engine、Compose v2 和 NVIDIA Container Toolkit 的 ARM64 Jetson 上，先在两个开发工作树分别构建并安装各自主 launch。用同一 Compose 项目管理两个原有服务。将项目与检出目录配置到 root 管理的 `/etc/zkxs/robot-core.env`：

```ini
ROBOT_COMPOSE_PROJECT=zkxs-dev
ZKXS_CORE_WORKTREE=/home/nvidia/zkxs-dev/robot_core
ZKXS_VISION_WORKTREE=/home/nvidia/zkxs-dev/vision
ROBOT_USB_DEV_DIR=/dev/zkxs-robot-core-dev-worktree
ZKXS_ORBBEC_ENABLED=false
```

从 `dev/robot_core` 检出执行 `sudo bash docker/deploy.sh install`。脚本将宿主部署文件安装到 `/opt/zkxs` 并启用 `zkxs.service`。切换前检查并停止旧的独立开发实例和旧启动单元。保留两份源码和安装产物。`ZKXS_ORBBEC_ENABLED=true` 时启用真实相机启动；设备必须已接入且允许容器用户访问。基础镜像与 Jetson 运行时参见 [robot_core](docker/robot_core/README.md) 和 [vision](docker/vision/README.md)。

日常启停用 `sudo systemctl start zkxs.service` 和 `sudo systemctl stop zkxs.service`。单元依赖 Docker 和现有 USB 投影服务，启动先 core 后 vision，停止顺序相反。容器内以各自的 `ros2 launch` 为前台入口。Docker 对非零退出最多重启三次。用 `journalctl -b -u zkxs.service`、`docker inspect` 和 `docker logs` 检查单元、容器重启计数和 launch 状态。vision 无 AI 节点时由自己的 launch 待命。两服务继续共享宿主网络和 Fast DDS 配置。
