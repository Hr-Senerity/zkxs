# Orbbec RGB-D 采集与回退

## Track 换装与启动

在 [docker/aether.env](../../../docker/aether.env) 选择 `AETHER_CAMERA_MODEL`，Core 和 Vision 使用同一值。默认 Track 相机为手动，MINI 禁用相机。更换型号后完整部署，核对序列号和 USB 端口限制，确认没有其他实例占用相机。两种型号都使用 YUYV 1280×720 彩色、Y16 深度，均为 30 Hz，硬件 D2C 目标为彩色网格。VIC 按需供给 NV12 共享池。

| Track 选型 | USB PID | 原始深度 | HW D2C 后的处理 |
|---|---|---|---|
| `orbbec_gemini_345lg`（默认） | `0x0813` | 640×480 | 同格直通，已核准的宽视场偏差按两套内参最近邻重采样一次 |
| `orbbec_gemini_336l` | `0x0807` | 640×360 | 仅同格直通，禁止套用 345Lg 的修正 |

336L 硬件对齐需要启用 NV12 池，以便驱动在发布前校验实际网格。关闭共享池时不可继续使用 HW 对齐。若更换了同型号但不同序列号的相机，请核对配置并重新启动相机进程。

两种入口都从硬件表读取 `frame`，作为只读参数 `camera_link_frame_id` 传给相机。该帧与 Sensor Kit 的安装帧一致，不能在采集 YAML 中覆盖。无需通过修改 `camera_name` 改变设备 ID 或光学帧。

- **整车入口**　`ros2 launch track_launch orbbec.launch.py` 传入已解析的型号和[车型配置](../../launch/track_launch/robot_core/config/devices/orbbec.yaml)。
- **独立调试**　`ros2 launch orbbec_drive orbbec_drive.launch.py camera_model:=orbbec_gemini_336l` 使用[驱动配置](config/orbbec.yaml)。省略型号参数时，先读环境选型，再取车型默认值。独立入口不更改整车选型。
- **配置解析**　每次只读上述其中一份文件。[解析器](../../../scripts/vehicle_config.py)将 `camera_models` 对应的深度宽高与 `/camera/camera.ros__parameters` 合并，`expected_device_pid` 由[硬件表](../../common/aether_device_launch/config/hardware.yaml)提供。不要在公共段重复填宽高或 PID。预检和启动解析按 `hw_d2c_depth` 核对所选型号的硬件对齐采集尺寸。独立调试也可传单型号平铺文件，同样检查尺寸。实物 PID 不符时不使用该设备。
- **对齐核查**　[网格判据](../OrbbecSDK_ROS2/orbbec_camera/include/orbbec_camera/camera_profiles.hpp)要求有效标定、毫米深度单位和 1280×720 输出。同格要求彩深宽高、`fx/fy/cx/cy` 一致。无法确认时拒绝该网格，不能仅改 CameraInfo 或用 Vision 二次缩放补救。共用安装位不代表两机内参通用。实测仍需检查中心、边缘及不同距离处的深度。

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
