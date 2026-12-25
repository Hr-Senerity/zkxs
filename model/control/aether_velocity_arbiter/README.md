# 车端速度仲裁

本包是 `robot_core` 内独立运行的 ROS 2 Jazzy C++20 节点。由任务执行器授予唯一软件速度源，节点持续发布仲裁后的车体速度。有部署身份时由 Track 的 Core 入口与网关、Task 一起启动。无身份时该入口保持待命。

## ROS 接口

| 方向 | 名称 | 类型与发布方 |
| --- | --- | --- |
| 输入 | `/navigation/cmd_vel` | `geometry_msgs/msg/TwistStamped`。controller_server 内 ControllerGuard 的唯一导航出口。 |
| 输入 | `/vision/cmd_vel`、`/teleop/cmd_vel` | `aether_velocity_arbiter/msg/AuthorizedTwist`。直控指令携当前授权代次、递增序号及源时间。Task 转发 App 摇杆指令并在释放会话时发送更高代次的撤权。仲裁器也会拒绝 `deadman=false` 的遥控指令并锁零。 |
| 输入 | `/control/speed_authorization` | `SpeedAuthorization`。任务执行器为唯一发布者。按当前选源以 10 Hz 续期；发更高代次的 `NONE` 可撤销。建议从仲裁状态读最高代次以跨执行器重启。 |
| 输入 | `/control/drive_safety` | `DriveSafety`。`track_sdk` 以新鲜 MCU 数据发布健康、遥控器急停和双侧轮速停稳状态。反馈缺失或故障时应停止上报健康。停稳由实际反馈判定。SBUS 摇杆与接管保留在 STM32。 |
| 输出 | `/control/cmd_vel` | `TwistStamped`。默认 50 Hz，包括锁零期间。仅 `linear.x` 和 `angular.z` 有值。`track_sdk` 消费并独立执行下行时效检查。 |
| 输出 | `/control/arbiter_status` | `ArbiterStatus`。输出状态、原因、最高代次、选源、急停锁存、反馈是否新鲜及底盘报告的停稳。 |
| 服务 | `/control/reset_estop` | `std_srvs/srv/Trigger`。仅允许授权的车内调用方操作。要求有效的健康、急停已解除和停稳反馈。 |
| 服务 | `/control/set_soft_estop`、`/control/reset_estop_checked` | 处理软件急停及带当前急停代次校验的复位。 |

速度输入订阅采用 best effort、深度 1，其余话题为 reliable、volatile，健康深度为 10，其余深度为 1。健康、授权和速度源使用同一 ROS 时间基准，均需提供有效源时间。看门狗还检查单调时钟记录的接收时效。DDS/部署侧需限制各输入的发布者和复位服务调用方。

`ArbiterStatus.reason` 说明当前状态。收到更新、有效且健康的程控或停车挡反馈，已锁零、无活动急停或锁存、无授权且未选源时，已消失的 `DRIVE_FAULT`、`HEALTH_TIMEOUT` 或 `HEALTH_UNAVAILABLE` 更新为 `NO_AUTHORIZATION`。重复或过期反馈不能清故障，旧授权和旧指令不会恢复。

停车挡下，反馈新鲜、健康、双轮停稳且无急停或锁存时，仲裁器在 `LOCKED / NONE` 下报告 `standstill_confirmed=true`，供 Task 核验静态地图和定位作业。`drive_healthy` 仍为 false，禁止接管和运动。切回程控后，必须取得新代次授权并重新完成零速后的停稳确认。遥控挡不提供这项静态确认。

## 接管、失联与复位

1. 任务执行器选出唯一速度源。Task 在满足停稳和交接条件后才授予 App 遥控，仲裁器只接受授权对应的 Topic。导航使用 Nav2 的原生避障。
2. 切换使用更高的 `lease_epoch`，先锁零。任务执行器用同代次续期，旧源及旧 Nav2 Goal 和恢复行为确认结束后才将 `handoff_complete` 置为 true。仲裁器从零速发送后取得新鲜停稳样本，连续两个以上的停稳报告须覆盖停稳时长，随后才允许新采样命令。原生 Nav2 指令无代次，旧 Goal 完全退出是任务执行器必须保证的交接前置条件。
3. 急停撤销授权。程控或 App 急停需要显式复位。仅在遥控或停车挡本地触发且满足同挡、反馈有效、已解除并停稳等条件时，允许本地复位。复位后仍需更高代次的授权和新指令。故障、健康/授权/指令超时或 App 松开使能都撤销授权。旧代次和旧序号会被丢弃。ROS 时间倒退时撤销授权并清除旧时钟的反馈。
4. 导航常规行驶、视觉和遥控共用平面速度校验。所有数值须有限，z 线速度和 x、y 角速度须为零，frame 允许空（兼容现有 Nav2）或已配置的车体 frame。当前授权源的有效 `vx、vy、ωz` 原值透传，撤权后三项归零。导航侧负责恢复直退和受保护规划倒车，两种倒车均禁止横移。仲裁器不解析车型、模式或驱动实例。各来源约束请求，Gateway 校验 App 模式，SDK 执行物理限制，track_sdk 拒绝非零横向。

## 单独运行和模拟

```bash
export ROS_DOMAIN_ID=176
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch aether_velocity_arbiter velocity_arbiter.launch.py
```

启动参数均为只读。默认授权、底盘反馈和速度指令超时分别为 250、250、200 ms，允许未来时间差 25 ms，停稳确认时长 150 ms。有效速度经授权后原值透传。导航收到首帧后，零速也须持续满足指令时效。等待或重规划由导航侧按实际阶段限时补零。Nav2、Vision、App 各自限制请求速度，Track SDK 在串口下发前统一执行物理限幅。仲裁参数见 [配置](config/velocity_arbiter.yaml)。这些值供软件联调使用，实车仍须验证轮速停稳阈值、制动能力、板端看门狗和最坏链路延时。

Nav2 和 Vision 首条速度等待分别由 `navigation_first_command_timeout_ms` 和 `vision_first_command_timeout_ms` 配置，默认均为 5000 ms。停稳和交接满足后开始按单调时间计时。同代次授权刷新只维持授权有效期。等待期间输出零速，首条指令仍须通过原 200 ms 新鲜度及授权后时间戳检查。首条超时撤权并报告 `FIRST_COMMAND_TIMEOUT`，运行中断流和遥操作沿用 `COMMAND_TIMEOUT` 与 200 ms 门限。急停、底盘未就绪和撤权立即生效。

隔离测试用模拟发布者持续发送 `DriveSafety` 和 `SpeedAuthorization`，与实车执行相同校验。仅填 `healthy` 和 `standstill` 不能取得授权。有效样本必须带有 `board_feedback=true`、板端在线、状态新鲜、有效挡位、有效停稳测量和相应的急停反馈。接管时可先报告 `standstill=false`，随后在零输出期间发送覆盖停稳窗口的多个 `standstill=true` 样本。观察 `WAITING_FOR_COMMAND` 后再发新时间戳的速度，按 `arbiter_status` 判定状态及原因。C++ 单元测试通过 `colcon test --packages-select aether_velocity_arbiter` 执行。
