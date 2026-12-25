# RANGER MINI 3.0（mini3.0）底盘驱动 · ranger_mini_sdk

本包适用于松灵 RANGER MINI 3.0 四驱四转底盘。版本 `0.1.2` 保留机械到位检查和 BMS 直报，更新换模轮速判断，新增可选的导航小角度修正和诊断。默认只读，带动力程控与动态制停尚未验收。

## USB-CAN 驱动依赖

本车使用 **candleLight USB-CAN** 适配器（USB VID:PID 为 `1d50:606f`）。**Linux 内核驱动名为 `gs_usb`，模块文件为 `gs_usb.ko`。** 驱动由 Jetson Orin NX 宿主机提供，三包源码不包含内核模块。离线录包回放无需连接适配器。

| 组件 | 名称 | 用途 |
|---|---|---|
| USB-CAN 驱动 | `gs_usb` | 将适配器注册为 SocketCAN 网络接口，本车实测为 `can1` |
| CAN 内核支持 | `can`、`can_dev`（驱动依赖名 `can-dev`）、`can_raw` | 提供 CAN 协议栈、设备支持和 SDK 使用的原始套接字 |
| 接口检查工具 | `iproute2` | 只读启动入口调用其中的 `ip` 检查接口状态和波特率 |
| 可选诊断工具 | `can-utils` | 提供 `candump`，用于查看 CAN 报文 |

本车 NX 的安装记录为 Jetson Linux R36.4.3、内核 `5.15.148-tegra`，驱动位于 `/lib/modules/5.15.148-tegra/updates/gs_usb.ko`。更换内核后需核对驱动与运行内核是否匹配。

在宿主机上执行以下只读检查。接口编号可能变化，请将 `can1` 替换为实际接口名。驱动链接的目标目录名应为 `gs_usb`。

```bash
uname -r
modinfo gs_usb
readlink -f /sys/class/net/can1/device/driver
ip -details link show dev can1
```

## 三包构建与接口兼容

随车型选型构建，复用项目的 `model/common/odom_all_model`、`model/common/aether_device_launch` 和 `model/control/aether_velocity_arbiter`。SDK 直接使用标准 `DriveSafety`、`ArbiterStatus`、`TwistStamped` 与 `UInt8`。不要求仲裁器增加车型字段、专用来源话题或机械回执。

加载 ROS 2 环境后，在项目根目录执行以下命令。这里仅构建三包及所需的项目依赖，不会启动节点。

```bash
colcon build --base-paths model/common/aether_device_launch model/control/aether_velocity_arbiter model/drivers/ranger_mini_sdk model/vehicle/ranger_mini_sensor_kit model/launch/ranger_mini_launch --cmake-args -DRM3_REQUIRE_PROJECT=ON -DBUILD_TESTING=ON
source install/setup.bash
ctest --test-dir build/ranger_mini_sdk --output-on-failure
```

`rm3_contract` 覆盖协议、运动学、换模中止和指令失效。`rm3_pivot_return` 在合成反馈下测试左右自旋后切回前进，以及单轮舵角未到位时的超时保护。`rm3_arbiter_compat` 检查单回路急停、模式请求先后顺序、撤权、重放和冲突。仅 SDK 消费 `RM3_REQUIRE_PROJECT`，其他包可能提示未使用该变量。

## 本车配置与授权

驱动包内的通用文件默认 `can0`。本车启动包的设备配置使用 `can1`，明确选择 `body_estop_only`，两份配置的 `enable_tx` 和三项验收声明均为假。启动配置只声明实物和验证状态，不会自动验证硬件。

本车有车身急停按钮，遥控器无独立急停键。SDK 把 `0x211` 故障字 bit 7 用作唯一硬件急停回路的锁存状态，无法据此读取按钮机械位置。bit 2 单独表示遥控失联。仅选择单路模式不能证明回路有效。未验收、数据过期或反馈不完整时，不用清零位证明已解除。软件锁止与底盘故障复位分开处理，恢复后须重新授权。

此型号只将已确认的物理车身回路映射到 `DriveSafety.remote_estop_valid/remote_estop` 这一路逻辑输入。需要 `body_estop_only=true`、`body_estop_configured=1`、`remote_estop_button_configured=0`，并完成 `safety_verified`。`body_estop_config_known=true`、`body_estop_configured=false` 表示没有额外独立的第二路输入。传感器实物清单与单回路来源保留在诊断 `body_estop_configured`、`remote_estop_button_configured`、`estop_evidence` 中。上层按字段显示的“遥控急停”在此车代表硬件急停。无有效证据时 `remote_estop_valid=false`，已观察的急停仍在汇总位报告。停车模式仅能提供静态停稳反馈，不能发送速度。

与 Track 一样，`healthy` 表示反馈健康，运动还必须通过急停、授权和底盘检查。单独置位 bit 7 会立即撤权、停机并上报急停，保留原始故障字，不重复报底盘故障或反馈中断。若同批收到触发与解除，先上报触发。解除需更新的完整反馈。

停车挡或遥控挡内新触发的本地急停，保持原挡、反馈持续健康、底盘已清除 bit 7 且车辆停稳后，公共仲裁器可自动清除本次本地锁存。程控挡触发、叠加 App 软急停、反馈失效或切换挡位时，不能依靠 bit 7 清零解除已有锁存。清锁不会恢复旧速度或旧授权。

## 实车只读入口

Jazzy 重新构建并加载本次交付后，在确认底盘资源独占、接口已经只听的环境运行下列入口。它不会配置或拉起链路，也不启动导航。

```bash
ros2 launch ranger_mini_sdk ranger_mini_passive.launch.py
```

入口通过 sysfs 查找唯一绑定 `gs_usb` 的 `1d50:606f` 设备，要求接口已 UP、ERROR-ACTIVE、LISTEN-ONLY、500000 bit/s 且无 LOOPBACK。缺失、多设备或参数不符时拒绝启动。使用与其他底盘驱动共用的互斥锁，强制关闭写入、车型确认、标定确认、安全确认以及模拟时钟。

离线 `replay_file` 入口强制 ROS 域 175 且网络命名空间只含回环设备，禁止 CAN 发送。回放日志按相对纳秒、十六进制 CAN ID、无分隔符十六进制帧内容三列读取。此隔离检查不改变真实 CAN 所用的 ROS 域。

## 控制和诊断约定

- /control/cmd_vel 与 /control/arbiter_status 使用 Reliable、depth 1、Volatile。单调时钟约束接收间隔，ROS 时钟检查命令时间戳。核验同一 stamp、DRIVING、来源、健康、急停、租约、base_link 及有限值。禁止横向速度和非平面分量。状态清零后拒绝较早命令和失效租约。
- 通过 `DriveSafety` 发布 `chassis_type=4WD`、`driver_instance` 和 `control_modes=[steering,pivot]`。实际可控能力仅在车辆、安全、标定三项审核完成且允许发送、状态健康后提供。驱动重启需先观察仲裁器锁零，等待更高代次。未完成审核的只读配置可以验证传感和诊断，不放行运动。
- 遥控仅在空闲停稳到 TELEOP 交接时接收 `/chassis/control_mode`。`UInt8` 的 0 对应 steering，2 对应 pivot，1 为不支持的 crab。请求不含代次，以同机 DDS 源时间戳和本次交接状态关联，缺失源戳、超时、重复或冲突不放行。模式请求不能充当速度授权。导航与视觉仍按已仲裁速度判断目标模式。
- 机械准备期间丢弃驱动力要求，按实测运动模式、四轮角度、轮速及切换标志连续到位 100 ms 后确认。仲裁器按输出时间给速度打戳，SDK 无法从输出还原原始 App 指令时间。在到位后额外等待两套时钟都超过 225 ms（当前上游命令有效期上限 200 ms 加允许未来偏差 25 ms），再采纳新配对样本。若修改仲裁器时限，必须同步检查这段保护窗口。速度和状态配对样本、必需传感反馈均按 85 ms 预算检查。
- /control/drive_safety、/odom、/diagnostics 深度 10，/tf 广播 odom → base_link。位姿和速度协方差当前为保守占位。电量显示无需配置曲线。可选的交叉核对曲线要求两组严格递增的整数数组，百分比覆盖 0 至 100。
- 无硬件反馈时不声明健康。启动进程对 CAN 接口加独占文件锁，并由项目启动入口申请设备锁。不同容器的文件锁未共享，实车部署前仍需核对唯一控制出口。
- 在写入配置满足条件时才提供 ~/request_can 服务。该服务仅在静止且待机时请求一次，必须等实际 CAN 权限回读。实体遥控器优先，禁止抢控。传输异常或换模超时后保持禁止输出，复查后重启。

**P08**　`battery_pct` 直接使用 `0x361` 的 `bms_soc`（0–100 的整数，包括真实的 0），`battery_pct_valid=1` 表示有效。电量缺失、越界、时间倒退、帧龄达到 1500 ms 或诊断报错时，有效位为 0，省略百分比。独立的 `battery_mv` 使用新鲜的 `0x211` 系统电压。可选曲线只输出 `battery_curve_check_pct`，不会填补未知值或影响控制权限。

网关以 `ranger_mini_sdk/can`、`ranger_mini_v3` 识别诊断来源。状态文本使用 `FEEDBACK_READY` 和 `FEEDBACK_INCOMPLETE`，详情在 `driver_reason`。有效 SOC 的诊断戳取实际 BMS 帧接收时间，重复显示同一帧不延长源时效。

## 近零指令与换模时序

控制器先校验授权、时效、坐标系和横向分量，再对合法的纵向速度和角速度做滞回处理。下表为测试初值。绝对值达到进入阈值时启用，降至退出阈值时归零，两者之间保持原启用状态。

| 输入 | 进入阈值 | 退出阈值 |
|---|---|---|
| 纵向速度 | `cmd_linear_on_mps` = 0.005 m/s | `cmd_linear_off_mps` = 0.002 m/s |
| 角速度 | `cmd_yaw_on_rad_s` = 0.015 rad/s | `cmd_yaw_off_rad_s` = 0.005 rad/s |

平移尚未启用且平移请求处于两阈值之间时，暂时保持零速，避免把小幅转弯误判成原地旋转。实测判停按四轮速度和 `standstill_wheel_rad_s` 判断。里程计使用独立的 `odom_wheel_deadband_mps`。

请求另一模式前，候选模式须稳定至少 60 ms，且已连续判停至少 150 ms。发出 0x141 后，确认 0x291 对应目标模式并完成切换，收到请求之后的轮速与舵角样本，连续满足确认条件至少 100 ms，等待新配对指令。切换期间轮端异常运动或等待达到 3 s 会锁止输出。

## 换模中止与恢复

本版将两份配置中的 `switch_wheel_tolerance_mps` 从 0.007 m/s 更新为 0.030 m/s，仅在已发出换模请求、等待到位时使用。发起换模和确认到位仍按 0.005 m/s 判停。单轮速度绝对值超过 0.005 m/s 且不大于 0.030 m/s 时继续等待，重新计算连续到位时间，不能据此放行运动。等待超时保护保持有效。

换模中检测到轮速超过换模容差时，控制器立即中止，记录四轮速度并撤销旧授权。仅在软件急停保持锁止、反馈连续有效、模式和舵角到位、车体及四轮速度均为零且新样本覆盖至少一秒时，才允许结束该次轮动引起的本地禁止状态。该处理不清除软件急停、底盘故障或换模超时。仍需人工复位和全新授权。可在诊断中检查 `switch_inhibited`、`settled_aborts` 和各轮的 `*_last_wheel_abort_mps`。

## 低速导航小角度修正

两份配置均设置 `nav_track_small_corrections: false`。该功能只适用于已获授权、已经稳定向前行驶且车速不超过 0.10 m/s 的导航指令。启用后，四轮实测舵角须同时符合中间角和目标角，单次目标变化上限为 0.059 rad。修正时保持转向速率限制，禁止加速。起步、倒车、遥控和换模不适用。合成反馈测试只核对控制逻辑，实车平顺性仍需独立验证。

诊断项 `nav_track_small_corrections` 表示功能开关。`nav_steer_requests` 统计导航转向请求，`nav_slew_zero`、`nav_alignment_zero`、`nav_unpaired_stops` 分别统计转向速率受限、轮角未对齐、授权与指令未配对导致的零速或停车。`nav_small_corrections` 记录小角度修正次数。

## 诊断与重启

- `/diagnostics` 中的 `switch_requests`、`switch_confirmed`、`switch_timeouts`、`switch_aborted` 为本进程累计次数。`switch_target`、`switch_elapsed_ms` 和 `switch_result` 表示最近一次请求的目标、发出后的耗时及结果。耗时不包含前置制动和判停。
- 0x221、0x271、0x281、0x291 必须有效，采样时间跨度不超过 30 ms，换模过程中暂停比对。行驶时用整车纵向速度减去四轮正解的 vx，自旋时用整车自旋角速度减去正解的 wz。行驶时不使用自旋字段代替转弯角速度。
- `feedback_pairs` 记录匹配次数。`feedback_valid` 表示是否有有效结果。有效时输出 `feedback_skew_ms` 和当前模式的 `feedback_delta_mps` 或 `feedback_delta_rad_s`。过期时清除当前差值，`peak_delta_mps` 和 `peak_delta_rad_s` 保留本次运行的绝对峰值。该比对用于诊断，实际偏差阈值须基于实车数据确定。
- 启动后拒绝带有启动前时间戳的授权，拒绝已识别并撤销的租约。若上游给未被新进程见过的旧租约重新打上当前时间戳，驱动仅凭现有消息无法判定其来源。正式联调需验证仲裁器、网关和任务执行器按新实例号清理会话。

## 固件对照

| ID | 手册 | 实现及未决事项 |
|---|---|---|
| 211 | 8 字节，20 ms | 大端状态、电压、32 位故障。核对急停、实际控制权和上电代次 |
| 221 | 8 字节，20 ms | 整车速度、自旋角速度、转角。按手册使用内转角定义，565 组中 561 组与内侧前后舵角半差相差不超过 1 mrad。右转回正 4 组例外 |
| 271 / 281 | 各 8 字节，20 ms | 舵角 0.001 rad，轮端速度 mm/s。速度与转角分别用带符号的 1–4 通道表重排为左前、右前、左后、右后 |
| 291 | 3 字节，20 ms | 运动模式、切换标志、驱动方式。运动模式 3 为驻车。独立字段 drive_mode 的 0 为电流驱动、1 为电压驱动 |
| 361 | 8 字节，手册 500 ms | SOC、SOH、电压 0.01 V、电流有符号 0.1 A、温度有符号 0.1 ℃。独立时效限 1500 ms |
| 421 / 141 | 手册 1 字节 | 采用 `mode_dlc: 1`。通用 ugv_sdk 的 V2 编码为 8 字节，首字节一致，后 7 字节补零。固定台架已记录单字节申请和回正反馈 |
| 111 | 8 字节，20 ms | 双阿克曼按目标 vx 与内轮角编码，自旋单独编码角速度。核实内轮角与速度定义、转向方向及静止打角能力 |

协议接收超时为 100 ms，控制反馈还要求五路必要反馈的最早样本年龄小于 85 ms。系统帧在线监测窗口为 3 s。调度延迟、底盘响应和实车制停必须分别测量。链路中断时不能保证主机请求的零速报文送达。

## 算法使用边界

- 轴距 0.494 m、轮距 0.370 m 来自本地 V3 参数，四轮半径、轮序、角度偏置和运动阈值是测试初值。假设原点在两轴中点，前后偏置以正距离填入。当前转换拒绝不对称轴距，合成数据验证不能代替几何校准。
- 车体速度按四轮矢量最小二乘求解，角速帧时间差上限暂设 30 ms，残差超限中止里程计并撤销运动。停稳只看新鲜实测速度。反馈异常、打滑、换模、超时等场景需结合真实数据复测。
- 普通转向的最小可达半径取 `max(min_turn_radius_m, wheel_track_m / 2 + front_axle_offset_m / tan(max_inner_rad))`。SDK 将 `ωz/vx` 限制在该半径允许的曲率内，再按前进、倒车、角速度、外轮转速及大舵角限速同比缩放。正常超限不撤销速度授权。按当前参数，`vx=0.05 m/s、ωz=0.12 rad/s` 的目标收敛到 `0.05 m/s、0.10 rad/s`。转向 CAN 帧发送速度和内轮舵角，自旋字段为零。
- 未通过线速度死区的非零平移请求保持停车，不转为自旋。自旋要求零平移、正确模式及轮位。普通转向保留舵角变化速率和到位检查。诊断 `steering_curvature_limited` 累计进入舵角控制的曲率限幅次数，包含等待到位的零速帧，不能据此推断车辆已经移动。导航轨迹仍需单独校验可达性，当前输出尚未实车标定。
