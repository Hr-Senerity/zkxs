# track_sdk

本包通过 USB CDC 接入 STM32 V1 的 CMD、STATE、HEARTBEAT。使用 STATE 有效位独立处理轮速、板端模式、急停来源、BMI088 和诊断。停车判定来自双轮反馈，车型匹配、心跳、STATE 和仲裁样本各自校验。

当前设计由 STM32 执行运动学逆解，将 NX目标速度分配给左右履带。NX 的 `track_sdk` 用实测轮速做运动学正解。**TODO** 后续将正解移到 STM32，迁移前双方确认新的反馈协议及切换方式，运行时只保留一个正解来源。里程计积分及 `odom → base_link` 仍归 NX，若需调整另行确认。

包内的 [config/track_sdk.yaml](config/track_sdk.yaml) 提供 D6 的车型码、轮速换算和 BMI088 量程。主动轮半径为 22 mm。两份配置均使用左右转数据反算的等效轮距 403 mm，供里程计正解和导航轮速上限校验使用。该值受履带滑移和地面条件影响，机械中心距应单独测量。独立驱动和[整车入口](../../launch/track_launch/robot_core/config/devices/track_sdk.yaml)均按当前实车配置 `serial_device: "/dev/ttyACM0"` 和 `body_estop_configured: 0`。本车未安装独立车身急停，遥控器急停仍参与判定。换车时应复核设备与急停配置，已安装独立车身急停填 `1`，尚未确认填 `-1`。独立启动和隔离测试可通过 `config:=/absolute/path/to/track_sdk.yaml` 指定实车或伪串口配置。[锁定版运动学库](../../common/odom_all_model/UPSTREAM.md)

| 输出接口 | 约定 |
| --- | --- |
| `/odom` | `nav_msgs/msg/Odometry`。串口帧不带板端时间戳，取 NX 接收并校验有效 STATE 时的 ROS 时间作为消息时间戳。积分使用 NX 本地单调接收间隔。`header.frame_id=odom`，`child_frame_id=base_link`。位姿在 `odom` 中表达，`twist` 在 `base_link` 中表达，同时填写两者的协方差。 |
| `/tf` | 动态 `odom → base_link`，时间戳和位姿与同一次 `/odom` 更新一致。 |
| `/control/drive_safety` | `zkxs_velocity_arbiter/msg/DriveSafety`，包含板端实际模式、遥控和车身来源、适用性、有效性及实测停稳。 |
| `/track_sdk/imu` | `sensor_msgs/msg/Imu`。仅在明确配置安装坐标系和量程时将有效分量换算为 SI。 |
| `/diagnostics` | 心跳、车型、STATE 健康，及有效性约束下的电池端 mV、电机电流原值、温度和故障。 |

定位层 MOLA 负责 `map → odom`，车体描述包 `track_sensor_kit` 负责 `base_link → sensor` 的静态安装外参。 [TF 发布归属](../../localization/README.md#tf-发布归属)

## 串口与 ROS 调度

独立线程通过 `poll` 等待串口可读，最长等待 5 ms。它负责收发、组帧、心跳、序号、状态时效及指令校验。ROS 订阅只交接最新仲裁状态和指令。定时器每 5 ms 取走安全反馈与最多 64 个待处理样本，在锁外计算里程计并发布。没有新样本时不重复积分或发布里程计。

ROS 发布延迟时，若串口仍连续收帧且最新反馈新鲜，里程计按原接收时刻依次积分。遇到积压达 100 ms 的样本，本轮只发布最后一个仍新鲜的样本，不补发历史 IMU、TF 或里程计。历史样本不参与安全状态或授权。队列满时每次只丢最老的一帧，保留部分从新起点接续，不跨缺口积分。若串口本身超时，仍丢弃积压并中断积分。

同一次读取内逐帧解析，共用 NX 接收时间。短批次仅在距前次有效状态不超过 40 ms、最多 4 帧、连续且批内安全状态一致时保留最后一个样本，不跨该批积分。批内出现的急停不会被尾帧覆盖。断序、超时、队列溢出均中断积分。心跳不能代替 100 ms 的 STATE 时效检查。

`/diagnostics` 分别报告解码帧数、保留样本数、批次拒收、前序过久或缺失、超过四帧、批内或入口断序、安全状态变化、读满、队列溢出及串口指令发送数。同一批可命中多个原因。每秒另报最大串口循环间隔和有效状态间隔，单位为微秒。

队列指标从驱动启动起累计。批量拒收属于串口解析阶段，队列溢出属于 ROS 消费阶段。

| 指标 | 含义 |
| --- | --- |
| `motion_queue_peak_samples`、`motion_queue_max_backlog_us` | 峰值队列长度及入队时新旧样本最大时间跨度 |
| `motion_queue_overflow_events`、`motion_queue_dropped_samples` | 连续溢出段数及被挤出的样本数 |
| `motion_queue_last_overflow_uptime_ms` | 最近一次溢出丢样时距驱动启动的毫秒数，未发生时为 0 |
| `motion_history_only_samples` | 只供本地处理、未向 ROS 发布的积压样本数 |

隔离回归在无网络、无设备的容器内运行。加载构建环境后执行 `ROS_DOMAIN_ID=167 python3 model/drivers/track_sdk/test/serial_pty.py`，脚本自行建立伪串口。

## D6 指令序号续接

NX 实车可在已有车辆配置中设置 `sequence_state_path`，指向持久卷上按车辆独占的绝对路径。驱动在发送前异步持久化一段新序号。相同 C 板启动计数的驱动重启会跳过上一段可能已用的序号，并以连续零速重新确认。

首次启用时，等 `/diagnostics` 出现 `WAITING_FOR_NEW_BOARD_GENERATION` 后，停车、触发 CH13，再按一次 C 板 RST。收到增加后的启动计数，驱动才为新会话分配序号。序号文件损坏、与设备不符或跳号窗口耗尽时，需要在停车状态归档旧记录并重新建立会话。可用 `command_sequence_status` 查看状态。
