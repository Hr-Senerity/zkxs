# RANGER MINI 3.0（mini3.0）启动与配置 · ranger_mini_launch

导航回放配置取自 Nav2 分阶段联调归档，本次 ROS 包版本为 `0.1.2`。与本次提交的 `ranger_mini_sdk`、`ranger_mini_sensor_kit` 共同集成。保留归档中的默认只读配置和导航回放限制。

## 启动入口

| 文件 | 作用 | 默认限制 |
|---|---|---|
| [ranger_mini_debug.launch.py](robot_core/launch/ranger_mini_debug.launch.py) | 启动单车 SDK，可选传感器外参 | 使用设备配置，默认关闭传感器，不启动导航 |
| [rm3_paired_readonly.launch.py](robot_core/launch/rm3_paired_readonly.launch.py) | 同时启动驱动和速度仲裁器 | 默认回放，要求有效的录包路径，强制关闭 CAN 发送 |
| [navigation.launch.py](robot_core/launch/function/navigation.launch.py) | 启动隔离的 Nav2 回放 | 仅接受回环网络及 ROS 域 175，依赖项目导航插件 |

在已构建并加载同版项目依赖的隔离环境中，可用已有的文本录包核对驱动和仲裁器。每行由相对纳秒时间、十六进制 CAN ID 和十六进制载荷组成，以空格分隔。

```bash
ros2 launch ranger_mini_launch rm3_paired_readonly.launch.py source:=replay replay_file:="/absolute/path/to/history.trace"
```

## 配置与依赖

- [本车设备配置](robot_core/config/devices/ranger_mini_sdk.yaml) 选用 `can1` 和单路车身急停。SDK 自带的通用配置使用 `can0`。两者默认关闭发送，均未声明车型、安全和标定验收通过。换模等待阶段的单轮速度容差为 0.030 m/s，停稳门限为 0.005 m/s。导航小角度修正默认关闭。
- [仲裁器参数](robot_core/config/devices/rm3_arbiter.yaml) 使用 100 Hz 发布频率、85 ms 反馈有效期和原始速度时间核对。原分支仲裁器仅提供基础接口，配对入口在该环境只用于反馈观察。RM3 专用的单路急停和速度来源核对需对应扩展版仲裁器。详见 [SDK 依赖说明](../../drivers/ranger_mini_sdk/README.md)。
- 联合核对 Airy 外参时，调试入口需同时设置 `with_sensors:=true` 和 `urdf` 的绝对路径。选择 [rm3_airy_review.urdf](../../vehicle/ranger_mini_sensor_kit/urdf/rm3_airy_review.urdf)。默认占位 URDF 会被拒绝。
- [点云和 IMU 配置](robot_core/config/function/date_adapter.yaml) 启用了静止回放的车身过滤框。栅格和 [导航参数](robot_core/config/function/nav2.yaml) 为联调初值。测试轮廓为 0.80 × 0.64 m。车端独立联调的 Smac State Lattice、MPPI 及配套行为树插件不在本包内。项目插件 `zkxs_cost_aware_smac` 和 `zkxs_dwb_hot` 由目标工作区提供。
- 两份行为树使用受保护的倒车恢复。回放配置和静止观察尚不能证明带动力停车、动态避障或自主行驶已通过验收。
