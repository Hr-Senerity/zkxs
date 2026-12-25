# Orbbec RGB-D 采集与回退

独立启动 `ros2 launch orbbec_drive orbbec_drive.launch.py` 使用[驱动配置](config/orbbec.yaml)，车型启动 `ros2 launch track_launch orbbec.launch.py` 使用[车型配置](../../launch/track_launch/robot_core/config/devices/orbbec.yaml)。每次启动只读一份完整配置。默认彩色为 YUYV 1280×720、30 Hz，深度采集为 Y16 640×480、30 Hz，硬件对齐后由驱动按实读内参把深度映射到彩色网格。VIC 为按需读取的 NV12 共享池供帧。

## 公共彩色参数服务

驱动与 Gateway 使用相同版本的 [aether_camera_interfaces](../../common/aether_camera_interfaces/srv/)。升级时两端一起构建并重启。服务名仍为 `/camera/p1_rgb_state` 和 `/camera/p1_rgb_apply`，类型分别为 `GetRgbState` 和 `ApplyRgb`，旧 Orbbec 服务客户端不能混用。厂商专有控制仍在驱动内。

读取结果包含启用状态、帧活跃性、自动曝光、可写曝光与增益的设备范围、预览依赖和已应用令牌。设备不支持的曝光或增益返回 null，不提供相应范围。写入 JSON 包含 `enabled`、`exposure`、`gain` 和非空 `p1_token`，仅允许附加可选的 `white_balance`。数值控制项为 null 时保持原值。自动曝光时拒绝手动曝光与增益，未支持的字段拒写。D2C、彩色点云、对齐查看器或 NV12 读者需要彩色时拒绝关闭。写入后需重新读取有效值、流状态与令牌。回滚无法确认时返回 `UNCERTAIN`。

白平衡按设备能力返回。原版 App 读取的 `values` 仍只有 `enabled`、`exposure`、`gain`。状态顶层另有 `white_balance`、`white_balance_bounds`、`auto_white_balance`，无法提供时对应项为 null。只有支持读写、自动白平衡明确关闭且数值为设备范围内整数时才接受手动设置。白平衡和曝光各自检查自动模式，共用回读、回滚和令牌机制。

Jetson 模式复用[公共 VIC 写入器](../../common/aether_nv12_frame/README.md)。停流汇总源复制、VIC 转换和共享池计数。无 VIC 的构建仍提供同一对参数服务，使用时须关闭共享池。

## Gemini 345Lg 回退到 MJPG

保留上述分辨率、帧率及深度缩放。先停用读者和相机，在所选配置的 `/camera/camera` 下逐项核对 `ros__parameters`。以下七项替换同名项，不能直接将片段用作完整文件。

```yaml
color_format: "MJPG"
enable_nv12_pool: false
align_mode: "SW"
align_target_stream: "COLOR"
frame_aggregate_mode: "full_frame"
enable_frame_sync: true
depth_registration: true
```

该档使用 SDK 软件对齐。保持完整帧对和同步，避免因沿用硬件对齐而从错误像素取深度。消费者直接使用对齐结果，不再缩放坐标。软件对齐会额外占用 CPU。

- 车型使用时，确保 Core 和 Vision 都已安装这份车型配置，再重启相机、Vision 和网关。Vision 默认读取 `raw`，需要直接读取原生 JPEG 时显式传入 `color_input:=mjpg`。
- 独立测试可将全量配置副本传给 `ros2 launch orbbec_drive orbbec_drive.launch.py config:=/tmp/rollback.yaml`。该覆盖只改变相机，Vision 仍读取车型配置，联测需显式指定 `color_input:=raw` 或 `color_input:=mjpg`。
- 关闭共享池后，网关无法提供 HEVC 彩色及同帧识别预览，也不会自动改播 JPEG。ROS 仍可按需订阅 `/camera/color/image_raw/compressed`。

恢复测距前，对照稳定场景中的深度边缘和中心、边缘目标，核对 `/camera/depth/image_raw` 为 1280×720 的 16UC1 图像、光学坐标系和内参与彩色目标网格相符。彩色和深度保留各自的采集时间。仅凭宽高相等无法确认对齐质量。
