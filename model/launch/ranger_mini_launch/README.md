# RANGER MINI 3.0（mini3.0）启动与配置 · ranger_mini_launch

导航回放配置取自 Nav2 分阶段联调归档，本次 ROS 包版本为 `0.1.2`。与本次提交的 `ranger_mini_sdk`、`ranger_mini_sensor_kit` 共同集成。保留归档中的默认只读配置和导航回放限制。

## 正式选型与只读边界

在两角色使用同一 `AETHER_VEHICLE_TYPE=ranger_mini`。与 Track 共用车型选择、[硬件表](../../common/aether_device_launch/config/hardware.yaml)、[启动策略](robot_core/config/startup.yaml)和[业务参数](robot_core/config/function/business.yaml)入口。默认车型仍为 Track。

- 底盘、Airy 和传感器外参默认手动。`ros2 launch ranger_mini_launch ranger_mini.launch.py` 通过[车型入口](robot_core/launch/devices/ranger_mini.launch.py)把本车 SDK 文件作为 `config` 传入，`replay_file` 为空。正式配置拒绝录包和模拟时间。底盘为 4WD，模式为 steering、pivot，换模及到位由 SDK 核验。
- 预检和启动只读取已配置的 SocketCAN。要求 Core 使用宿主网络，唯一的 gs_usb 适配器 (1d50:606f) 匹配车型 can1，UP、ERROR-ACTIVE、500000 bit/s、无回环，默认 LISTEN-ONLY。探针只尝试绑定，不改链路或发帧。电量取 `ranger_mini_sdk/can` 的 `ranger_mini_v3`。
- [底盘参数](robot_core/config/devices/ranger_mini_sdk.yaml)保持 `vehicle_verified`、`safety_verified`、`calibration_verified` 和 `enable_tx` 全为 false。车辆、安全与标定三项缺一都不能开启 CAN 发送。单路急停、模式反馈、转向标定、轮径、安全限值和安装外参仍需现场验收。仲裁器的 `command_timeout_ms + max_future_ms` 为 200 + 25 ms，超过 225 ms 拒绝加载。

MINI 只选择 Airy。[Box](robot_core/config/function/date_adapter.yaml) 在 `lidar_link` 内按 MINI 自身安装尺寸排除车体，X 为 [−0.674, 0.048] m，随后执行 5 cm 体素过滤。MOLA 车型入口固定 `MOLA_TF_FOOTPRINT_LINK=""`，不发布额外的单位静态 TF。历史 URDF 不用于本入口。

## 业务开关与运行条件

[业务配置](robot_core/config/function/business.yaml)与 Track 同样开启虚拟摇杆、固定路线、持续跟随、地图包传输、地图管理、定位模式切换和业务进程管理。业务开关不授予控制权。SDK 处于只读状态，任务授权、停稳、急停及底盘发送限制仍然有效。

- **导航与整组业务**　[正式导航入口](robot_core/launch/function/navigation.launch.py)要求 `enable_business_process_control` 和 `enable_tx` 同时成立。当前拒绝并报告 `read-only CAN (enable_tx=false)`。按 [Task 业务组启动逻辑](../../connect/aether_task_executor/src/business_processes.cpp)，MOLA、Grid 和 Nav2 依次启动，Nav2 未就绪会触发整组启动失败并尝试停止已启动的组内进程。因此七项已配置开放，整组运行就绪与实车执行仍待验证。不得通过改写验收标志绕过限制。
- **相机与点云**　Airy 与内置 IMU 沿用现有配置。媒体总开关开启，保留点云预览能力，实际出图需雷达运行。相机仍为 `disabled`，[相机参数](robot_core/config/devices/orbbec.yaml)禁用彩色、深度及相机 TF，硬件表的 `camera_mount: false` 保持不变。当前不提供彩色、识别或深度预览。
- **Vision**　[车型许可](vision/config/capabilities.yaml)为 `[1, 2]`，分别对应 AprilTag 对正停车和 QR 定距跟随。启动时与主控许可取交集，再检查相机、外参及算法输入。当前待命上报 `available_vision_ids: []`，两项启动均被拒绝。App 以运行时可用列表为准。仅在隔离副本模拟具备外参与彩色时，默认已知边长的标记可用，补齐同格深度后未知边长 QR 也可用。实际运动仍需新鲜数据、TF 和有效授权。

## 调试与隔离回放

升级时请同时更新车型包与 SDK。单路车身急停参数为 `body_estop_only`。两个调试入口在连接实物前都读取所选 SDK 参数文件并检查只读配置，拒绝 `enable_tx: true`。只读联调监听实车时使用 `ros2 launch ranger_mini_launch ranger_mini_paired_readonly.launch.py source:=listen`。

| 文件 | 作用 | 默认限制 |
|---|---|---|
| [ranger_mini_debug.launch.py](robot_core/launch/ranger_mini_debug.launch.py) | 启动单车 SDK，可选传感器外参 | 使用设备配置，默认关闭传感器，不启动导航 |
| [ranger_mini_paired_readonly.launch.py](robot_core/launch/ranger_mini_paired_readonly.launch.py) | 同时启动驱动和速度仲裁器 | 默认回放，要求有效的录包路径，强制关闭 CAN 发送 |
| [navigation.launch.py](robot_core/launch/function/navigation.launch.py) | 启动隔离的 Nav2 回放 | 须显式传入 `offline_replay:=true`，仅允许网络接口只有 lo 且 ROS 域为 175，依赖项目导航插件 |

在已构建并加载同版项目依赖的隔离环境中，可用已有的文本录包核对驱动和仲裁器。每行由相对纳秒时间、十六进制 CAN ID 和十六进制载荷组成，以空格分隔。

```bash
ros2 launch ranger_mini_launch ranger_mini_paired_readonly.launch.py source:=replay replay_file:="/absolute/path/to/history.trace"
```

## 配置与依赖

- [本车设备配置](robot_core/config/devices/ranger_mini_sdk.yaml) 选用 `can1` 和单路车身急停。SDK 自带的通用配置使用 `can0`。两者默认关闭发送，均未声明车型、安全和标定验收通过。换模等待阶段的单轮速度容差为 0.030 m/s，停稳门限为 0.005 m/s。导航小角度修正默认关闭。
- [只读联调仲裁器](robot_core/config/devices/ranger_mini_arbiter.yaml) 使用通用参数。单路车身急停的硬件适配在 SDK 内完成。调试入口可通过 `with_sensors:=true` 使用[候选外参](../../vehicle/ranger_mini_sensor_kit/README.md)。
- [点云和 IMU 配置](robot_core/config/function/date_adapter.yaml) 保留静态回放滤框。统一话题为 `/lidar/points_raw`、`/lidar/points_filtered`、`/lidar/imu_raw`、`/lidar/imu`。加速度已为 SI 单位，缩放系数 1.0。
- [导航配置](robot_core/config/function/nav2.yaml) 保留 MINI 的 HotDWB 和受保护倒车恢复。测试轮廓为 0.80 × 0.64 m，保护余量 0.05 m。静态回放未验证转向扫掠、动态避障、带动力停车或自主行驶。
