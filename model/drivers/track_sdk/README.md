# track_sdk

本包通过 USB CDC 接入 STM32 V1 的 CMD、STATE、HEARTBEAT。使用 STATE 有效位独立处理轮速、板端模式、急停来源、BMI088 和诊断。停车判定来自双轮反馈，车型匹配、心跳、STATE 和仲裁样本各自校验。

当前设计由 STM32 执行运动学逆解，将 NX目标速度分配给左右履带。NX 的 `track_sdk` 用实测轮速做运动学正解。**TODO** 后续将正解移到 STM32，迁移前双方确认新的反馈协议及切换方式，运行时只保留一个正解来源。里程计积分及 `odom → base_link` 仍归 NX，若需调整另行确认。

独立运行 `ros2 launch track_sdk track_sdk.launch.py` 时，节点读取包内的 [config/track_sdk.yaml](config/track_sdk.yaml)。该文件维护 D6 底盘的 USB 串口、车型码、轮速换算和 BMI088 量程参数。当前 USB 序列号为 `3073356C3034`，主动轮半径为 22 mm，履带中心距为 200 mm，独立车身急停适用性为未知。更换板卡时需核对 USB 序列号。隔离测试仍可用 `config:=/absolute/path/to/track_sdk.yaml` 指定伪串口和测试车型码。[锁定版运动学库](../../common/odom_all_model/UPSTREAM.md)

| 输出接口 | 约定 |
| --- | --- |
| `/odom` | `nav_msgs/msg/Odometry`。串口帧不带板端时间戳，取 NX 接收并校验有效 STATE 时的 ROS 时间作为消息时间戳。积分使用 NX 本地单调接收间隔。`header.frame_id=odom`，`child_frame_id=base_link`。位姿在 `odom` 中表达，`twist` 在 `base_link` 中表达，同时填写两者的协方差。 |
| `/tf` | 动态 `odom → base_link`，时间戳和位姿与同一次 `/odom` 更新一致。 |
| `/control/drive_safety` | `zkxs_velocity_arbiter/msg/DriveSafety`，包含板端实际模式、遥控和车身来源、适用性、有效性及实测停稳。 |
| `/track_sdk/imu` | `sensor_msgs/msg/Imu`。仅在明确配置安装坐标系和量程时将有效分量换算为 SI。 |
| `/diagnostics` | 心跳、车型、STATE 健康，及有效性约束下的电池端 mV、电机电流原值、温度和故障。 |

定位层 MOLA 负责 `map → odom`，车体描述包 `track_sensor_kit` 负责 `base_link → sensor` 的静态安装外参。 [TF 发布归属](../../localization/README.md#tf-发布归属)

## D6 指令序号续接

NX 实车可在已有车辆配置中设置 `sequence_state_path`，指向持久卷上按车辆独占的绝对路径。驱动在发送前异步持久化一段新序号。相同 C 板启动计数的驱动重启会跳过上一段可能已用的序号，并以连续零速重新确认。

首次启用时，等 `/diagnostics` 出现 `WAITING_FOR_NEW_BOARD_GENERATION` 后，停车、触发 CH13，再按一次 C 板 RST。收到增加后的启动计数，驱动才为新会话分配序号。序号文件损坏、与设备不符或跳号窗口耗尽时，需要在停车状态归档旧记录并重新建立会话。可用 `command_sequence_status` 查看状态。
