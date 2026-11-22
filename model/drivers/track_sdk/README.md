# track_sdk

本包通过 USB CDC 接入 STM32 V1 的 CMD、STATE、HEARTBEAT。使用 STATE 有效位独立处理轮速、板端模式、急停来源、BMI088 和诊断。停车判定来自双轮反馈，车型匹配、心跳、STATE 和仲裁样本各自校验。

当前设计由 STM32 执行运动学逆解，将 NX目标速度分配给左右履带。NX 的 `track_sdk` 用实测轮速做运动学正解。**TODO** 后续将正解移到 STM32，迁移前双方确认新的反馈协议及切换方式，运行时只保留一个正解来源。里程计积分及 `odom → base_link` 仍归 NX，若需调整另行确认。

独立入口 `ros2 launch track_sdk track_sdk.launch.py config:=/absolute/path/to/track_sdk.yaml`。仓库默认 YAML 将串口路径、车型、轮径、等效履带间距和 IMU 标定留空，物理急停适用性为未知。实车接入时由硬件核对后提供专用配置。隔离夹具通过伪终端提供自己的配置和车型码。 [锁定版运动学库](../../common/odom_all_model/UPSTREAM.md)

| 输出接口 | 约定 |
| --- | --- |
| `/odom` | `nav_msgs/msg/Odometry`。串口帧不带板端时间戳，取 NX 接收并校验有效 STATE 时的 ROS 时间作为消息时间戳。积分使用 NX 本地单调接收间隔。`header.frame_id=odom`，`child_frame_id=base_link`。位姿在 `odom` 中表达，`twist` 在 `base_link` 中表达，同时填写两者的协方差。 |
| `/tf` | 动态 `odom → base_link`，时间戳和位姿与同一次 `/odom` 更新一致。 |
| `/control/drive_safety` | `zkxs_velocity_arbiter/msg/DriveSafety`，包含板端实际模式、遥控和车身来源、适用性、有效性及实测停稳。 |
| `/track_sdk/imu` | `sensor_msgs/msg/Imu`。仅在明确配置安装坐标系和量程时将有效分量换算为 SI。 |
| `/diagnostics` | 心跳、车型、STATE 健康，及有效性约束下的电池端 mV、电机电流原值、温度和故障。 |

定位层 MOLA 负责 `map → odom`，车体描述包 `track_sensor_kit` 负责 `base_link → sensor` 的静态安装外参。 [TF 发布归属](../../localization/README.md#tf-发布归属)
