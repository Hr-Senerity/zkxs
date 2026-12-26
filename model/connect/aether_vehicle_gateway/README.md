# V1 车端网关

遥控能力取自 SDK 新鲜的 `DriveSafety`。网关核对驱动实例、板端反馈、车型标识和模式列表格式。单车按实报开放模式，组控由 App 取全员交集。Track 上报 `steering`，MINI 在允许遥控时上报 `steering`、`pivot`。不按底盘类型增减模式。

启动必填 `control_mode`，必须在实报列表中。Gateway 在 Task 受理并复核会话后仅发布一次 `/chassis/control_mode`，SDK 按需接入。模式通知不能证明机械到位。每帧速度必须包含三个有限数值。App 根据模式计算，未用轴填零。Gateway 校验会话、租约与指令格式，经 Task、仲裁器转发。驱动重启或能力失效后拒绝旧会话命令。常规行驶下零线速偏航能否执行由各 SDK 按运动学和物理约束决定。

深度预览 `front_depth/depth_low` 使用 `rvl_depth_mm`，按需最近邻缩小至 320×180 包围盒，按原宽高比输出，16 位毫米值，0 无效。逐帧 RVL，最高 10 Hz，每帧最多 192 KiB。需要与支持 RVL 的 App 同步更新。深度和点云限频独立，同一深度帧复用编码，仍受终端和整车带宽预算约束。

`model/connect/aether_vehicle_gateway` 在 `robot_core` 内提供 Android、PC 和本机界面共用的车辆身份、任务租约和状态。独立 HTTPS/WSS 进程按配置监听一个或多个车端地址。车内 ROS adapter 发布 `/task_executor/control_lease`，调用 `/aether_task_executor/mutate`、`/aether_task_executor/get`，订阅任务和就绪状态、仲裁、安全和里程计。现有任务执行器负责 Nav2 Goal，现有仲裁器决定速度输出。

| 外部入口 | 用途 |
| --- | --- |
| `_aether-robot._tcp.local.` | 宿主 Avahi 在本链路发布，TXT 含 `id`、`api=1`、`name`。不同网口上的候选按认证后的车号和证书身份去重。 |
| `GET /api/v1/pair/info`、`POST /api/v1/pair/start`、`POST /api/v1/pair/finish`、`POST /api/v1/session/refresh` | OPAQUE 一车一码配对及会话续期。 |
| `POST /api/v1/session/unpair` | 已认证观察者或操作者解除自己的配对。请求 UUID 和秘密确认后的回执可匿名回放七日。 |
| `GET /api/v1/state`、`WSS /api/v1/events` | 全量快照、事件游标、重放、心跳和新鲜位姿、车速。 |
| `POST /api/v1/control/leases`、`/{lease_id}/renew`、`/{lease_id}/release` | 两个入口共用单租约，取得或释放变更控制 revision，正常续期保留 revision。租约过期只撤销后续远程写权限，本地任务仍受车内就绪和安全链约束。 |
| `POST /api/v1/tasks`、`GET /api/v1/tasks/{task_id}`、`POST /api/v1/tasks/{task_id}/cancel` | 单点或有序多点导航、查询和取消。拒绝旧租约或错误坐标绑定。坐标代次改变也会推进控制 revision，覆盖同一地图版本重新加载的情况。 |
| `WSS /api/v1/map/stream` | 独立订阅实时二维地图。按车鉴权，要求 `preview:read`，每车最多两个终端，每终端一条连接。首订或重连发送完整快照，后续按内容或几何变化推送，最高 2 Hz。与媒体通道共用出口配额。 |
| `GET /api/v1/map/preview`、`GET /api/v1/maps`、`POST /api/v1/maps/{save,load}` | 单次读取当前栅格、查看归档目录、保存与加载地图。归档预览及地图包走 HTTPS。 |
| `POST /api/v1/localization/initial_pose`、`GET /api/v1/jobs/{job_id}` | 在当前地图坐标内设初始位姿，查询地图与定位作业的受理、完成或失败。 |
| `WSS /api/v1/media` | 认证后按需订阅 HEVC 彩色、同帧识别结果、深度 16 位 RVL 和 Zstandard 点云。 |

独立网关默认关闭地图和媒体。Track 与 MINI 从各自的 `robot_core/config/function/business.yaml` 启用业务开关。实际媒体档位还取决于硬件和启动策略。MINI 默认禁用相机，CAN 只读。单终端本机会话无需配置共享镜像，跨终端共享会话才要求配置 `fleet_session_id` 和 `fleet_view_publisher`。导航、编队跟随和遥操作仍由 Task 校验并仲裁授权。网关状态使用定位/导航就绪、底盘和实际里程计反馈，来源过期显示未知。生产 ROS 写权限仍需由车端网络或 DDS 策略限制。

`health.battery_pct` 只接收所选 SDK 的 `/diagnostics`。启动参数 `battery_diagnostic_name` 与 `battery_hardware_id` 必须均非空且分别精确匹配诊断的 `name` 与 `hardware_id`，默认值为 `track_sdk/serial` 和 `STM32`。要求反馈在线且新鲜，诊断级别低于 `ERROR`，消息为 `FEEDBACK_READY` 或 `FEEDBACK_INCOMPLETE`，且只有一个 0–100 的有效 `battery_pct`。有效 0% 返回 0，缺失、无效、离线或消息时间与接收时间任一过期（满 2 秒）时返回 `null`。Track SDK 根据 STM32 电压和车型放电曲线估算百分比，网关仅转发显示。

解除配对和回执同事务提交。回执只存秘密摘要，独立容量 4096 条，满时返回 `429 UNPAIR_QUOTA_EXCEEDED`。已解除终端的 HTTPS 令牌失效，活动 WS 停止发送新保护数据并关闭。本人持租时同步发布失权，其他终端的租约、车码及车辆数据保留。隔离验证使用 `test/live_gateway.py --scenario self_unpair`。

[网关到 Task](src/ros_adapter.cpp)的遥控、视觉调用分别等待 200 ms、250 ms，普通服务默认 1200 ms。物理停稳 `safety.standstill_confirmed` 与仲裁确认 `safety.arbiter_standstill_confirmed` 分开报告。仲裁消息或健康反馈过期时后者为 null。

当前运行实例输入锁零时，状态的 `vision.input_error_code` 返回 `INPUT_TIMEOUT`，其他情况返回 null。旧识别结果失效，原操作 `result` 与 `error_code` 保持独立。

## 部署选型（V1 只读）

经现有认证读取 `GET /api/v1/state` 时，顶层可选对象 `hardware` 包含五个字符串。例如

```json
{"hardware":{"vehicle_type":"track","lidar_model":"rs_airy","imu_model":"rs_airy","camera_model":"orbbec_gemini_345lg","compute_model":"orin_nx"}}
```

Track 换装 Gemini 336L 时，示例中的 `hardware.camera_model` 为 `orbbec_gemini_336l`。该值不证明相机已上线。设备 PID 和对齐网格由[采集驱动](../../drivers/orbbec_drive/README.md)核验，媒体协议和坐标系不随选型变化。

车型启动入口传入同名的 `hardware.*` 只读 ROS 参数。独立启动时五项均空则省略整个对象，部分缺失或标识格式错误会拒绝启动。网关不推测型号，也不提供修改入口。选型在本进程内不变，WSS 事件按原游标增量更新，无需逐条携带选型。网关重启后旧游标触发 `resync_required`，客户端重新读取完整快照并替换旧状态，包括新快照省略选型的情况。

选型不证明设备在线或可用。运动模式仍查 `capabilities.chassis_type` 和 `capabilities.control_modes`，视觉查 `capabilities.vision_control` 与 `vision.available_vision_ids`，媒体查 `capabilities.media_profiles`。原有身份、权限及租约约束不变。

媒体总开关 `enable_media_preview` 默认关闭。开启时，`enable_depth_preview`、`enable_cloud_preview` 分别控制深度、点云，缺省均为真。只有编入 HEVC 支持且开启 `enable_nv12_preview`（缺省为真）才提供 RGB 和识别档位。车型启动入口按选型和启用策略传入各开关；禁用相机时关闭深度和 NV12，禁用雷达时关闭点云。订阅仅匹配本次进程已声明的档位，档位可用不保证此刻有新鲜帧。

## 地图、定位和媒体扩展

- `enable_map_management: true` 同时在网关和 `aether_task_executor` 中开启地图接口及编排。在同一 ROS 域启动 MOLA、`aether_mola_grid` 和 Nav2，将网关、任务执行器与栅格节点的 `map_root` 指向同一目录。任务执行器发布 `/task_executor/readiness` 和 `/task_executor/map_view`，网关通过首帧时间戳和 `map_load_time` 核对绑定。加载标识非零且绑定有效时，后续新图直接来自 `/map`。若加载标识为零，仍要求时间戳匹配。切换或失效发送 `invalidate`，客户端清除旧图。采用 `track_launch` 的全量代价地图发布配置，以便机器人静止时仍能核对两张代价地图的更新时间。载图成功后进入等待初始位姿，收到新扫描、融合位姿和同刻 TF 后才报告定位就绪。
- 无先验图会话由负责启动建图的 ROS 节点声明。它在 `/localization/session_readiness` 发布 `aether_task_executor/msg/Readiness`，提供有效的 `LOCALIZATION_SESSION` 绑定、非空会话 ID，以及作为 `coordinate_epoch` 的 ROS 会话启动纳秒值。消息的 `stamp` 是每次状态发送的 ROS 时间。执行器要求状态持续更新，且预览和首存使用会话开始后发布的有效栅格。加载已保存地图后由执行器管理定位绑定。启用相应能力后，地图包通过 `GET/PUT /api/v1/maps/{map_id}/{version}/bundle` 传输，定位模式切换通过 `POST /api/v1/localization/mode` 提交。
- `enable_media_preview: true` 启用媒体能力。Track 从车型 `config/devices/orbbec.yaml` 读取 `enable_nv12_pool` 和 `nv12_socket`，分别传入网关 `enable_nv12_preview` 和 `nv12_socket`。启用且编入 NVENC 时，`rgb_hevc` 与 `recognition_hevc` 共享一个按需 Reader 和编码器，读取 `/camera/color/nv12/frame` 与对应池。识别档只转发已运行功能的同帧结果。最后一个订阅结束后释放对应读者。编译时缺少 Jetson 多媒体头文件或车型关闭共享池时，不声明这两档。编译时已启用但运行时插件或间接依赖缺失，能力列表仍可能有这两档。收到有效池数据后若编码器持续失败，约 3 秒后返回 `stream_ended/ENCODER_FAILED`。无有效源为 `SOURCE_LOST`。不自动降级 JPEG。深度默认读取 `/camera/depth/image_raw`，可用 `depth_preview_topic` 覆盖。
- 独立网关和 Core 默认按需订阅 `/lidar/points_filtered`，多个客户端共用一个 Best Effort 订阅，仅保留最新帧。Core 可通过 `AETHER_POINTCLOUD_PREVIEW_TOPIC` 重映射，显式指定 `/lidar/points_raw` 会增加原始点云的 DDS 传输开销。点云通过扫描时刻的 TF 转到 `base_link`，地图叠加使用同一时刻的变换。
- 点云预览统一使用 `stream_id=lidar_preview`、`source=lidar`。实际订阅话题见媒体描述和 WSS `subscribed.actual` 的 `source_topic`。`source_kind` 按话题名标为 `filtered`、`raw` 或 `custom`，不推断具体滤波参数。使用默认 Core 预览无需额外订阅管线内部原始点云。
- 状态快照的 `health.lidar` 和 `health.lidar_detail` 来自 `/diagnostics` 中的 `aether/lidar_pipeline`。`hardware_id` 必须精确匹配启动参数 `lidar_diagnostic_id`（默认 `airy_lidar`，MID-360S 为 `livox_mid360s`）。参数为空时忽略雷达诊断。状态为 `STARTING`、`READY`、`EMPTY`（时间戳前进但连续至少三帧滤波点云为空）、`STALE`（断流或时间戳停滞）或 `NOT_READY`，尚未收到或满 2 秒未更新时为 `UNKNOWN`。仅供显示，任务与控制授权仍由原有逻辑判断。

## 急停复位与任务恢复

`capabilities.estop_reset` 和 `capabilities.task_resume` 表示接口已部署。两条请求均需当前租约，正文包含 `vehicle_id`、`lease_id`、`lease_epoch`、`request_id` 和 `expected_revision`。租约及 revision 用十进制字符串。

- `POST /api/v1/safety/estop/reset` 使用 `safety.revision`。已配对操作者持有本车当前有效租约即可请求复位。复位入口读取 `capabilities.estop_reset`。只有急停已释放、锁存有效、健康反馈新鲜且停稳才允许复位。200 返回当前 `safety`，仲裁器仍保持锁零。网关崩溃或下游超时导致复位结果不明时，原请求返回 `RESET_UNCONFIRMED`，先核对最新状态，该请求不会再次执行复位。
- `POST /api/v1/tasks/{task_id}/resume` 使用 `task.revision`。快照、任务 GET 与事件均携 `resume_allowed` 及 `resume_block_reason`。租约仍由 App 独立校验。202 表示已受理，任务 ID 保留，执行代次加一。新 Goal 接受后才进入 `RUNNING`。

此次增加了 `TaskView`、`GetTask` 回执字段和仲裁状态/带代次复位 Service。网关、执行器、仲裁器与使用这些车内消息的客户端应以同一提交构建。旧版单点任务日志可读，新日志包含有序目标和已确认进度。

## 独立启用

这里的 YAML 地址和手工发现命令供网关独立调试。Orin NX 联合部署从 [main 部署入口](https://github.com/Hr-Senerity/Aether_OS/blob/main/README.md#jetson-双容器部署)开始，默认使用 `auto` 和 `aether-discovery.service`，由实际监听地址驱动发现。

1. 为容器用户准备 owner-only 身份目录，放置车辆 `certificate.pem` 和 `private-key.pem`，私钥权限 `0600`。正式证书、私钥、配对凭据和 SQLite 状态留在车端。默认 `/workspace/aether/maps/vehicle_gateway` 已被 Git 忽略。证书或车号变化会拒绝复用原数据库，需要现场重新建立信任。
2. 在已有 core 环境加载 `install/robot_core/local_setup.bash`。启动 `ros2 launch aether_vehicle_gateway gateway.launch.py params_file:=/path/to/gateway.yaml`。默认只监听回环。部署 LAN 时在 `bind_addresses` 明确填写同一台 NX 的各个入口，保证 Avahi 广播接口与 HTTPS 可达入口一致。
3. 在 NX **宿主**启用 Avahi 后，单独运行 `bash model/connect/aether_vehicle_gateway/scripts/publish_discovery.sh <vehicle_id> <port> <name>`。部署时先启动 HTTPS，再启动发现发布；关闭顺序相反。在哪些接口发现由宿主 Avahi 配置决定，应用容器无需访问 D-Bus。
4. 使用 Jetson 本机车辆连接管理显示一车一码。终端经 OPAQUE 配对后初始为观察者，本机按终端授权操控。旧 `POST /api/v1/pair` 返回 404。可用本地 `gateway_identity.py revoke --terminal <id>` 撤销指定终端的配对和会话。

网关将票据和令牌以散列形式存储。SQLite 持久记录资源计数、已受理写入和发送给执行器前的任务意图。重启会清除活动租约、产生新 WSS 事件代次，同时保留终端会话和幂等记录。重试会用执行器的只读 `lookup_only` 确认上次是否受理，失效租约不能凭旧意图启动新任务。修改了内部 `MutateTask.srv`，执行器、网关与内部 ROS 测试客户端须由同一提交重新构建。外部 JSON 接口未引入该字段。

网关在取权回执声明 `lease_renew_sequence`。每次续期必须携带 `renew_seq`，值为正十进制整数字符串，同一租约允许跳号。当前最高序号的原样重试回放原回执并维持原到期时刻，迟到旧号返回 `LEASE_RENEW_STALE`。缺少序号返回 `422 INVALID_ARGUMENT`，网关仅保留最新一笔续期回执。续期回执随租约终止或网关重启清除。释放回执持久保留 24 小时且单独豁免业务账本容量，可以在业务账本已满时释放；重复释放只回放原回执。业务写满返回 `WRITE_QUOTA_EXCEEDED`。

## Jetson 隔离验收

在既有 core 容器源目录内执行。使用独立安装路径，底盘与生产 Nav2 保持停用。

```bash
source /opt/ros/jazzy/setup.bash
source install/robot_core/local_setup.bash
root=/tmp/aether-gateway-check
install -d -m 700 "$root"
printf '{}\n' > "$root/defaults.yaml"
export COLCON_DEFAULTS_FILE="$root/defaults.yaml" CMAKE_BUILD_PARALLEL_LEVEL=2
colcon --log-base "$root/log" build --executor sequential \
  --base-paths model/connect/aether_vehicle_gateway model/control/aether_velocity_arbiter model/connect/aether_task_executor \
  --build-base "$root/build" --install-base "$root/install" \
  --packages-select aether_velocity_arbiter aether_task_executor aether_vehicle_gateway \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source "$root/install/local_setup.bash"
export ROS_DOMAIN_ID=189 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
python3 model/connect/aether_vehicle_gateway/test/live_gateway.py \
  --directory "$root/run-$(date +%s)" --bind <NX_LAN_IP> --port 18443 --hold-after-s 60
```

脚本生成私有测试证书和临时状态，启动测试实例和模拟 Nav2、里程计、就绪及安全数据。另在 Jetson 宿主执行 `bash model/connect/aether_vehicle_gateway/scripts/publish_discovery.sh aether-gw-check 18443 'Gateway validation'`。在**同网段另一台机器**单独验证 mDNS 解析与监听端口可达性。

```bash
python3 model/connect/aether_vehicle_gateway/test/discover.py \
  --interface-ip <CLIENT_LAN_IP> --vehicle aether-gw-check \
  --expect-address <NX_LAN_IP> --expect-port 18443
```

结束后停止测试发现进程。独立保存测试输出和代码版本，删除临时测试私钥或用 owner-only 目录保留到本轮结束。正式双网及真实底盘留待现场验收。

在同一隔离安装和 ROS 环境中运行 `live_gateway.py --scenario lease_renew_quota --directory "$root/renew-$(date +%s)" --port 18493` 可复测续期与业务配额。该场景使用回环 HTTPS、真实续期请求与模拟 Nav2，并只在自身的临时 SQLite 文件中填充业务记录至生产阈值。

### 2B 自动验收、2C 手动联调入口

在现有 core 容器从仓库根目录执行上节构建命令，将隔离根目录改为 `/tmp/aether-connect-2b`。加载该安装目录后使用 `ROS_DOMAIN_ID=191` 与 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`。

```bash
export ROS_DOMAIN_ID=191 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
root=/tmp/aether-connect-2b
source "$root/install/local_setup.bash"
python3 model/connect/aether_vehicle_gateway/test/live_gateway.py \
  --scenario 2b --directory "$root/estop-$(date +%s)" --port 18445
```

2C 需要交互时，以新私有目录运行同一个脚本，改用 `--scenario serve --hold-after-s 900 --bind <NX_LAN_IP> --port 18446 --vehicle aether-2c-check`。它启动真实仲裁器、执行器和网关，以及模拟 Nav2、就绪和底盘。宿主可用发现脚本公布相同车号和端口。用 `--directory <运行目录>/identity` 运行本地配对工具，请按受控渠道把一次性票据和指纹交给使用者。测试坐标绑定是 `saved_map`、`map`、`yard-v1`、版本 `9`，单点可使用 `x_m=1.25, y_m=-0.4, yaw_rad=0.3`；这个场景没有提供地图预览。

测试操作员可在该运行目录本地原子替换 `fixture-controls.json` 以模拟物理急停和停稳，如 `{"estop":true,"standstill":false}`，再设置为 `{"estop":false,"standstill":true}` 模拟释放和停稳。可选布尔值 `drive_enabled` 控制安全反馈是否更新，`cancel_can_finish` 控制模拟 Goal 是否允许完成取消握手。该文件只由测试程序使用，不通过 HTTP 暴露。手动场景到期后停止测试进程并移除测试私钥。

## 终端权限

仅状态连接 `WSS /api/v1/events` 在心跳中按该连接的凭据重新鉴权，返回 `terminal_id` 和当前 `permissions`。这两个字段不进入共享状态增量或重放历史，地图、媒体连接的心跳也不携带。权限变更只更新本终端，不推进共享修订。Aether Pilot 原地更新，不轮换令牌、不自动取权。降为只读时清除本地租约、遥控状态和待重试的取权、释权请求，迟到的旧取权回执不得恢复控制。网关在原租约检查中复核持有人仍为 `operator`，降级按原失效流程撤权，正常 TTL 不变。鉴权失效时终止连接。旧网关不推送权限。仅在单车页可见、没有预览且本端为只读时低频刷新。旧可写端不周期断流，取权、续租或释权收到 `FORBIDDEN` 时回到只读并刷新。

2026-12-25，NX 增量部署和 Windows Aether Pilot 测试版 0.0.103 覆盖安装后，完成实装静态联验。两轮持租降权均触发撤权，重授权限后需手动取权。主动释权后再降权，原页面同步变为只读。临时观察端连续核对 213 次私有心跳，始终只读。车端无存图时，切图列表和预览均显示“车端暂无保存地图”。未测试带图切车、媒体预览或运动。
