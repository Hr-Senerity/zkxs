# track_sdk

预留本车 STM32 底盘驱动目录。驱动负责串口速度指令下发、轮速与诊断回读，以及根据轮速测量和底盘参数计算轮里程计。串口协议、轮径及底盘运动学参数确认后再实现。

当前设计由 STM32 执行运动学逆解，将 NX目标速度分配给左右履带。NX 的 `track_sdk` 用实测轮速做运动学正解。**TODO** 后续将正解移到 STM32，迁移前双方确认新的反馈协议及切换方式，运行时只保留一个正解来源。里程计积分及 `odom → base_link` 仍归 NX，若需调整另行确认。

启动规划由 `track_sdk/config/track_sdk.yaml` 管理串口及驱动参数，独立入口 `track_sdk/launch/track_sdk.launch.py` 显式启动驱动并加载配置。

| 输出接口 | 约定 |
| --- | --- |
| `/odom` | `nav_msgs/msg/Odometry`。串口帧不带板端时间戳，取 NX 接收并校验有效 STATE 时的 ROS 时间作为消息时间戳。积分使用 NX 本地单调接收间隔。`header.frame_id=odom`，`child_frame_id=base_link`。位姿在 `odom` 中表达，`twist` 在 `base_link` 中表达，同时填写两者的协方差。 |
| `/tf` | 动态 `odom → base_link`，时间戳和位姿与同一次 `/odom` 更新一致。 |

定位层 MOLA 负责 `map → odom`，车体描述包 `track_sensor_kit` 负责 `base_link → sensor` 的静态安装外参。 [TF 发布归属](../../localization/README.md#tf-发布归属)
