# Aether OS 履带底盘驱动 `track_sdk`

本包位于 `Aether_OS/model/drivers/track_sdk`，用于车型 `track`（运动学类型 `diff_t`）。配套[固件仓](https://github.com/Hr-Senerity/Aether_STM32)位于项目工作区的 `STM32/Aether_STM32`，选择 `G11_TRACK` 或 `G20_TRACK`。ACK 需独立 SDK，预留的 DIFF2 即使同属差速也不能复用 TRACK 匹配码。第三方 `ranger_mini` 使用 `ranger_mini_sdk` 和 SocketCAN。

本包通过 USB CDC 接入 Aether STM32 串口 V2 的 CMD、STATE、HEARTBEAT。使用 STATE 有效位独立处理轮速、板端模式、急停来源、BMI088 和诊断。停车判定来自双轮反馈，车型匹配、心跳、STATE 和最终速度样本各自校验。

当前设计由 Aether STM32 执行运动学逆解，将目标速度分配给左右履带，并独立处理遥控、挡位、急停和制动。NX 上的 `track_sdk` 用实测轮速做正解，积分里程计并发布 `odom → base_link`。Aether Pilot 的控制请求经车端鉴权、授权和仲裁后才进入最终速度链路。SDK 不处理终端权限或 Aether Cloud 会话。

## 构建与配置

在 [Core 开发容器](../../../docker/robot_core/README.md#jetson-开发容器)内使用与车型配置一致的 Aether OS 工作树。依赖见 [package.xml](package.xml)。[启动文件](launch/track_sdk.launch.py)通过 `aether_device_launch` 申领 `track_drive` 并启动 `track_sdk_node`。整车入口已占用设备时不要再启动独立实例。

```bash
cd /workspace/aether
bash scripts/build-workspace.sh robot_core
source /opt/ros/jazzy/setup.bash
source install/robot_core/setup.bash
ros2 pkg prefix track_sdk
```

[Core 默认配置](../../../docker/robot_core/colcon-defaults.yaml)关闭 `BUILD_TESTING`。启用测试后，[CMake](CMakeLists.txt) 才注册 `track_protocol`、`track_motion`、`track_battery`。上述命令不启动底盘。

包内的 [config/track_sdk.yaml](config/track_sdk.yaml) 提供 track 的驱动匹配码 `0x5A4B0001`（十进制 1514864641）、轮速换算和 BMI088 量程。主动轮半径为 22 mm。两份配置均使用左右转数据反算的等效轮距 403 mm，供里程计正解和各来源的履带速度约束使用。该值受履带滑移和地面条件影响，机械中心距应单独测量。独立驱动和[整车入口](../../launch/track_launch/robot_core/config/devices/track_sdk.yaml)均按当前实车配置 `serial_device: "/dev/ttyACM0"` 和 `body_estop_configured: 0`。本车未安装独立车身急停，遥控器急停仍参与判定。换车时应复核设备与急停配置，已安装独立车身急停填 `1`，尚未确认填 `-1`。独立启动时可向 launch 传入 `config:=/absolute/path/to/track_sdk.yaml`。下文伪串口测试直接启动节点并覆盖串口参数。[锁定版运动学库](../../common/odom_all_model/UPSTREAM.md)

## 车型匹配与反馈保护

[驱动实现](src/node.cpp)分开判断在线、车型匹配（MATCH）和反馈健康。MATCH 指本地比较结果，串口上没有独立的 MATCH 帧。

- 心跳高 32 位必须等于非零配置 `model_code=0x5A4B0001`。配置为 0 表示未确认，其他非零值在初始化时被拒绝。在线但未确认或不匹配时，诊断为 `MODEL_UNCONFIRMED_OR_MISMATCH`，不允许运动。启动代次变化会清空旧样本，同一连接已退役的代次不再接受。
- STATE 新鲜且车型匹配后，SDK 才解析挡位、急停和停稳。挡位必须有效，遥控急停来源须有效，车身急停配置须明确，已安装时也须有有效反馈。健康判定还要求差速运动学模型已初始化、双轮反馈有效且无已确认的关键底盘故障。手柄能力另行判断，只有配置为 `diff_t` 且模式列表仅含 `steering` 时才生成驱动实例标识。
- `healthy` 不代表处于程控挡或急停已释放。下发新速度还要满足程控且无急停。实测停稳由左右轮反馈共同决定，不能用停车挡、断流或零速指令代替。

## 下发速度

Track 的控制输入只有 `/control/cmd_vel`（`geometry_msgs/msg/TwistStamped`，Reliable、Volatile、Keep Last 1）。系统应保证速度仲裁器是唯一发布者。SDK 不直接订阅导航、视觉或终端速度，也不在节点内验证发布者身份。任务层管理授权和撤权，`aether_velocity_arbiter` 执行授权检查、选源和软急停。Track 不订阅 `/control/arbiter_status`，不检查 `lease_epoch`。SDK 仍用 `DriveSafety` 上报真实底盘反馈。

- 仲裁器默认 50 Hz，无授权时持续发零。串口可用、反馈健康、程控且无实体急停时，SDK 按新样本下发，包括新鲜零速。每个样本最多下发一次，SDK 不定时重发旧速度。
- 要求 `base_link`、有限平面速度、`vy=0`，时间戳严格递增，拒绝未来戳和年龄达到 100 ms 的样本。串口线程保留原始样本年龄，以 ROS 时间和本机单调时钟中先到的期限判超时。重复或倒序时间戳不续期。
- 持续收零和断流分开处理。断流到期时，若此前正在发送、仍为程控且串口可写，尽力补发一次零速后停发。暂时写阻塞时重试停车。恢复程控、反馈恢复或超时停车后，只接收恢复或停车之后的新样本。STM32 的独立 CMD 超时保护不变。

[物理限幅](src/motion_limits.cpp)对所有有效授权源使用相同的 track 配置。前进 1.00 m/s、倒车 0.60 m/s、角速度绝对值 2.00 rad/s、左右各 450 rpm。先按轮半径换算单侧最大线速度，再用 `|v| + 轮距/2 × |ω|` 计算两侧中较大的速度绝对值。取前后方向、转向、单侧履带三个需求与各自上限之比的最大值，超过 1 时将 v 和 ω 同除以该值。track 帧按 float 精度向界内修正。

超过 1.5 倍仍按同一规则缩放，单纯限幅不改变租约、遥控会话或授权代次。配置缺失轮径、轮距或上限非法时拒绝启动。实车速度以轮速反馈为准。

| 输出接口 | 约定 |
| --- | --- |
| `/odom` | `nav_msgs/msg/Odometry`。串口帧不带板端时间戳，取 NX 接收并校验有效 STATE 时的 ROS 时间作为消息时间戳。积分使用 NX 本地单调接收间隔。`header.frame_id=odom`，`child_frame_id=base_link`。位姿在 `odom` 中表达，`twist` 在 `base_link` 中表达，同时填写两者的协方差。 |
| `/tf` | 动态 `odom → base_link`，时间戳和位姿与同一次 `/odom` 更新一致。 |
| `/control/drive_safety` | `aether_velocity_arbiter/msg/DriveSafety`，包含板端实际模式、遥控和车身来源、适用性、有效性及实测停稳。匹配 track 在线反馈时附带本次 SDK 实例及 YAML 配置的 `diff_t` 能力，仅发布 `steering`，允许零线速差速转向。track 不订阅 `/chassis/control_mode`，非零横向不下发。 |
| `/track_sdk/imu` | `sensor_msgs/msg/Imu`。仅在明确配置安装坐标系和量程时将有效分量换算为 SI。 |
| `/diagnostics` | 心跳、车型、STATE 健康，及有效性约束下的电池端电压 `battery_mv`、估算电量 `battery_pct`、电机电流原值、温度和故障。 |

定位层 MOLA 负责 `map → odom`，车体描述包 `track_sensor_kit` 负责 `base_link → sensor` 的静态安装外参。 [TF 发布归属](../../localization/README.md#tf-发布归属)

## 电池电量显示

STM32 的 track V2 STATE 提供电压，单位为 mV，`measurement_valid` 的 bit4 指示读数有效。SDK 保留最新 `battery_mv`，每个诊断周期（约 1 秒）取该窗口内有效样本的平均电压，按 `battery_curve_mv` 和 `battery_curve_pct` 分段线性插值并四舍五入。结果写入 `/diagnostics` 的 `track_sdk/serial` 下唯一的 `battery_pct` 字段，取值 0–100。网关直接读取该字段。

两组参数为等长、严格递增的整数数组，百分比首尾为 0、100。当前 22.4 V、12 Ah 电池按 2 A 放电图近似取点。20.65 V 及以下显示 0%，25.55 V 及以上显示 100%。原曲线底部约 5% 的电量留作余量，其余标定点按 `(原百分比 - 5) × 100 / 95` 取整后写入 YAML，SDK 直接插值。带载、温度及电压回升会影响估算，尤其在放电平台区。该值仅用于显示，不改变电池的实际截止电压或底层保护。

曲线缺失或非法时停用估算。电压有效位为 0、读数为 0 或 65535、反馈中断均清空窗口。没有有效样本、车型不匹配或 STATE 过期时省略 `battery_pct`。更换电池后按对应放电曲线更新实际加载的 YAML。

## 串口与 ROS 调度

独立线程通过 `poll` 等待串口可读，最长等待 5 ms。它负责收发、组帧、心跳、状态时效及指令校验。ROS 订阅只交接最新最终速度及其接收时间。定时器每 5 ms 取走安全反馈与最多 64 个待处理样本，在锁外计算里程计并发布。没有新样本时不重复积分或发布里程计。

ROS 发布延迟时，若串口仍连续收帧且最新反馈新鲜，里程计按原接收时刻依次积分。遇到积压达 100 ms 的样本，本轮只发布最后一个仍新鲜的样本，不补发历史 IMU、TF 或里程计。历史样本不参与安全状态或授权。队列满时每次只丢最老的一帧，保留部分从新起点接续，不跨缺口积分。若串口本身超时，仍丢弃积压并中断积分。

同一次读取内逐帧解析，共用 NX 接收时间。短批次仅在距前次有效状态不超过 40 ms、最多 4 帧且批内安全状态一致时保留最后一个样本，不跨该批积分。批内出现的急停不会被尾帧覆盖。超时及队列溢出均中断积分。心跳不能代替 100 ms 的 STATE 时效检查。

`/diagnostics` 分别报告解码帧数、保留样本数、批次拒收、前序过久或缺失、超过四帧、安全状态变化、读满、队列溢出及串口指令发送数。同一批可命中多个原因。每秒另报最大串口循环间隔和有效状态间隔，单位为微秒。

队列指标从驱动启动起累计。批量拒收属于串口解析阶段，队列溢出属于 ROS 消费阶段。

| 指标 | 含义 |
| --- | --- |
| `motion_queue_peak_samples`、`motion_queue_max_backlog_us` | 峰值队列长度及入队时新旧样本最大时间跨度 |
| `motion_queue_overflow_events`、`motion_queue_dropped_samples` | 连续溢出段数及被挤出的样本数 |
| `motion_queue_last_overflow_uptime_ms` | 最近一次溢出丢样时距驱动启动的毫秒数，未发生时为 0 |
| `motion_history_only_samples` | 只供本地处理、未向 ROS 发布的积压样本数 |

## 隔离回归与验证范围

[串口回归](test/serial_pty.py)自行创建伪串口并启动已安装的驱动。仅在无硬件映射、网络接口只有 `lo` 的独立测试容器运行。脚本检查域号和网卡，单独修改域号不能代替网络隔离。

```bash
cd /workspace/aether
source /opt/ros/jazzy/setup.bash
source install/robot_core/setup.bash
ROS_DOMAIN_ID=167 python3 model/drivers/track_sdk/test/serial_pty.py
```

2026-12-25 的 P0-8 静态联验覆盖 NX 重部署及 Windows Aether Pilot 0.0.101 升级至 0.0.102。底盘、雷达和相机未启动，串口未打开，无 `DriveSafety` 发布端。该记录不覆盖实车运动、急停或传感器收帧。项目工作区证据见 `outputs/p08-migration-owner/README.md`。

后续 NX 与 Windows 0.0.103 仅静态复核权限变化和空地图提示，未启用底盘或传感器。P0-10 合入后未重新部署，尚未完成新配套整车验证。项目工作区记录见 `outputs/p09-installed-owner/README.md` 和 `outputs/p10-owner/README.md`。

## track 串口 V2

帧头为 A5 5A、版本 02、消息号，随后直接接载荷和小端 CRC16。CMD、STATE、HEARTBEAT 整帧分别为 18、40、14 字节。三轴 CMD 用 `0x24`，依次为 float32 LE 的 vx、vy、wz，CRC 覆盖 Byte 2–15。旧 `0x21` 停用。上下位机需要成对更新，仅收到心跳和 STATE 不能证明下行兼容。Track 只发送 vy=0，拒绝非零横移样本，正在发送时按既有停发流程尽力发送一次三轴零速。三类帧均无帧序号，V1 固件不能混用。[帧解析](src/protocol.cpp)和[心跳处理](src/node.cpp)使用 STATE `0x22` 和 HEARTBEAT `0x23`。从字节 0 起算，心跳字节 4–7 为启动计数，8–11 为车型匹配码，均为小端 uint32。G11 与 G20 共用 TRACK 匹配码，遥控型号不参与匹配。

按各类有效帧的本地单调接收时刻独立计时。相同内容再次到达会刷新对应计时器，轮询旧缓存、无效帧及其他类型的帧均不续期。满 100 ms 无有效 STATE 或满 3 s 无有效心跳，NX 停发。程控时板端满 100 ms 未接纳合法 CMD，目标归零。发现超时应先处理失效并清积压，禁止延用旧指令。收帧间隔无法证明源端生成时间，无法识别合法帧的重放或精确统计跳帧。
