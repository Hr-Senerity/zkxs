# track_sdk

预留本车 STM32 底盘驱动目录。驱动负责串口速度指令下发、轮速与诊断回读，以及根据轮速测量和底盘参数计算轮里程计。串口协议、轮径及底盘运动学参数确认后再实现。

| 输出接口 | 约定 |
| --- | --- |
| `/odom` | `nav_msgs/msg/Odometry`。使用测量的源时间戳，`header.frame_id=odom`，`child_frame_id=base_link`。位姿在 `odom` 中表达，`twist` 在 `base_link` 中表达，同时填写两者的协方差。 |
| `/tf` | 动态 `odom → base_link`，时间戳和位姿与同一次 `/odom` 更新一致。 |

定位层 MOLA 负责 `map → odom`，车体描述包 `track_sensor_kit` 负责 `base_link → sensor` 的静态安装外参。 [TF 发布归属](../../localization/README.md#tf-发布归属)
