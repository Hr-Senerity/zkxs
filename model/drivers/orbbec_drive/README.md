# Orbbec RGB-D 采集与回退

独立启动 `ros2 launch orbbec_drive orbbec_drive.launch.py` 使用[驱动配置](config/orbbec.yaml)，车型启动 `ros2 launch track_launch orbbec.launch.py` 使用[车型配置](../../launch/track_launch/robot_core/config/devices/orbbec.yaml)。每次启动只读一份完整配置。默认彩色为 YUYV 1280×720、30 Hz，深度采集为 Y16 640×480、30 Hz，硬件对齐后由驱动按实读内参把深度映射到彩色网格。VIC 为按需读取的 NV12 共享池供帧。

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
