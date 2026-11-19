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

每个容器的开发构建模板放在自己的 Docker 配置目录。在 `dev/robot_core` 先初始化 [Orbbec 源码子模块](docker/robot_core/README.md)，再从开发容器的仓库根目录构建已发现的包。`vision` 模板待建立 `zkxs_vision_bringup` 后使用。

```bash
COLCON_DEFAULTS_FILE="$PWD/docker/robot_core/colcon-defaults.yaml" colcon build
COLCON_DEFAULTS_FILE="$PWD/docker/vision/colcon-defaults.yaml" colcon build
```

两份模板都从 `model/` 发现 ROS 包。当前 `robot_core` 构建发现的全部包，`vision` 选择入口及其工作区依赖。跳过列表默认留空。开发环境启用 `symlink-install`，CMake 默认使用 `RelWithDebInfo`，两个构建分别写入各自的 `build/`、`install/` 和 `log/` 子目录。

## Jetson 双容器部署

在已安装 Docker Engine、Compose v2 和 NVIDIA Container Toolkit 的 ARM64 Jetson 上，将完整仓库放在由 root 管理的 `/opt/zkxs`。已有镜像时执行：

```bash
cd /opt/zkxs
sudo ./docker/deploy.sh
```

缺少镜像时，先在 Jetson 验证构建源，再执行 `sudo ./docker/deploy.sh --build`。可在 `/etc/zkxs/robot-core.env` 设置部署参数和基础镜像来源，参见 [robot_core](docker/robot_core/README.md) 和 [vision](docker/vision/README.md)。使用简单的 `KEY=value` 格式。已有旧版实例时，在维护窗口停用旧串口和相机映射定时器，再按原 Compose 项目名部署。

脚本复用 USB 设备同步服务，将两个容器以宿主网络启动，并显示运行状态。当前两个容器以等待进程保持运行，业务节点随开发接入。脚本会启用 USB 同步定时器，双容器在重启宿主后可再次用同一命令启动。
