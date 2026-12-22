# V1 车端任务执行器

ROS 2 Jazzy C++20 独立节点。负责单点和有序多点导航、查询与反馈、取消、急停等待及显式恢复。地图编排在同一执行器内与导航串行受理。网关负责终端认证、租约和 HTTPS/WSS。ROS 调试入口限车内或隔离测试域。部署须限制各写入端的发布及 Service 调用权限。

| 接口 | 类型与约定 |
| --- | --- |
| `/zkxs_task_executor/mutate` | `MutateTask`。提交、取消和恢复。提交校验租约 revision，后两者校验任务 revision。业务失败以 `error_code` 返回。 |
| `/zkxs_task_executor/get` | `GetTask`。按车号和任务 ID 查询，空任务 ID 取当前或最近任务。 |
| `/zkxs_task_executor/fleet_follow` | 设置 `enable_fleet_follow:=true` 后启用。START/UPDATE 校验控制租约版本；RESUME 校验任务版本及停稳条件。姿态使用本车 `map` 系，车队会话、领导代次、参考版本、注册修订与绑定在同一任务中固定。每个新参考携严格递增的序号、1–600 ms 的 TTL 及绝对截止时间，终端与 NX 需同步时钟。 |
| `/task_executor/status` | `TaskStatus`。可靠、transient local，历史详情用查询接口。反馈用独立 `feedback_seq`，任务 revision 不随反馈更新。 |
| `/task_executor/view` | `TaskView`。现有任务状态和实时可恢复判据一并发布，`GetTask` 使用同一判据。判据随安全及就绪反馈更新，任务日志中仍保存原始 `TaskStatus`。 |
| `/task_executor/readiness` | `Readiness`。启用地图编排时由本执行器发布，提供已保存地图版本或无图定位会话，以及定位、TF、代价地图与导航就绪。切图或重置时标为未就绪，分配更大的 `coordinate_epoch`。即使重载同一版本也推进此代次。仅刷新栅格时沿用绑定。关闭地图编排时可接可信的外部就绪发布者。 |
| `/task_executor/control_lease` | `ControlLease`。由车端网关发布现有授权快照，带车端时间、主体、租约 ID、代次及 revision。执行器验证快照，租约签发、续期和终端鉴权由上游负责。 |
| `/control/drive_safety`、`/control/arbiter_status` | 使用已有仲裁包消息。实车停稳应来自实际履带轮速，测试由隔离发布者模拟。 |
| `/control/speed_authorization` | `SpeedAuthorization`。执行器为当前选源续期，仅在 Nav2 接受当前 Goal 后授予 `NAVIGATION`。撤销发送更高代次的 `NONE`。 |
| `/zkxs_task_executor/teleop`、`/teleop/cmd_vel` | 启用 `enable_teleop` 后，执行器校验租约、会话、序号、命令时效和数值有限性，核对驱动实例以防重启后续用旧会话，再将 x、y 线速度与 z 角速度以 `AuthorizedTwist` 原值转发给仲裁器。模式和车型能力由 Gateway 校验，Task 的遥控服务不传模式。启动会话需已停稳及当前没有导航交接、地图操作或其他速度授权。释放、失租、超时、急停或底盘不可用会撤销 `TELEOP` 授权。 |
| `/navigate_to_pose`、`/navigate_through_poses` | 官方 Nav2 Actions。车内 `map`，单位米和弧度，使用各自的默认行为树。多点目标顺序保留。 |
| `/zkxs_task_executor/begin_map_job` | `BeginMapJob`。校验车号、控制租约、版本以及导航任务占用。协调成套地图保存、加载和 `/initialpose`。 |
| `/task_executor/map_view` | `MapView`。发布作业、模式、绑定、预览有效性和栅格时间戳。核对地图加载边界，供网关确认首图归属。稳定绑定及非零加载标识下，网关按变化推图，无需逐帧等待此消息。 |

持续跟随启动一个带 `config/fleet_follow.xml` 的 Nav2 NavigateToPose Goal。执行器通过车内 `/goal_update` 更新本车目标，BT 以 2 Hz 重规划。该话题限执行器写入。与普通单车任务不同，持续跟随依赖活动租约和新鲜参考。执行器用 20 ms 的单调时钟检查周期监测本地截止时间，超期或失租后撤权、取消 Nav2 Goal，并等待仲裁与底盘确认停稳；已过期的 UPDATE 无法续期。恢复必须带新的有效参考。进程重启后沿用任务日志的人工恢复边界。

请求 `request_id` 为 UUID。以主体、车辆和请求 ID 持久保存受理结果，同键同负载返回原结果，同键异负载返回 `ID_CONFLICT`。任务 ID 随受理生成，恢复保持原 ID 并增加执行代次。多点从已确认前缀之后的剩余位姿恢复，原始目标序列保留。尝试再次下发旧 Goal 的回调按任务 ID 与执行代次隔离。已受理的任务在终端租约失效后可继续，本车安全与就绪失效立即撤销速度授权。

取消时进入 `CANCELING`，并等待 Nav2 Goal 终态（包括迟到受理后再取消）、仲裁确认更高代次已锁零，以及锁零确认之后的新鲜停稳反馈。超时仍保持锁零并报告 `STOP_UNCONFIRMED`。遥控器急停由仲裁器独立锁零，执行器保留业务任务并进入 `WAIT_ESTOP`。通过受控入口调用已有 `/control/reset_estop_checked`，随后显式恢复任务。恢复会重新校验地图绑定、旧 Goal 结束、新鲜停稳和本地就绪，再提交下一代 Goal。导航的速度和避障由 Nav2 负责，固定路线进度继续读取新鲜车体 TF。

任务及幂等受理记录存于 `state_file`，幂等窗口 24 小时，最多 4096 条。只对执行器重启时读到的非终态任务启动 [F22 核验](src/restart.cpp)。保留任务 ID、执行代次和历史回执，禁止续跑。同一进程内的 `BLOCKED` 仍走原显式恢复流程。

1. 每 100 ms 复查。向仲裁器发更高代次的 `NONE`，等新鲜同代 `LOCKED/NONE`、健康反馈和锁零后采集的实际停稳。健康停车挡可确认静止，不取得运动授权。急停仍按原规则解除。
2. 受管任务保存 Linux 启动标识、PID 命名空间、Nav2 独立进程组和授权代次下限。内核确认旧系统重启，或同一 PID 命名空间内旧组已退出，才可采信进程退出证据。旧账本缺来源或容器命名空间改变时，可手动启动业务。需受管启动、生命周期激活及七路 Action 端点唯一、稳定匹配，不依赖地图或定位就绪。新端已有活动仍阻断。
3. 检查 `navigate_to_pose`、`navigate_through_poses`、`follow_path`、两种 `compute_path`、`backup`、`wait` 的保留状态。同一发布端及 Goal UUID 的终态才能消除已观察的活动，或须证实旧组退出且相应旧端消失。独立运行且无受管证明时要求七路均有新鲜完整状态，标准 Nav2 若只按变化发布，可能持续保护。无消息、服务消失、新客户端没有 Goal 均不能单独放行。
4. 将 `FAILED / INTERRUPTED_BY_RESTART` 写盘成功后才恢复待命。存储故障保留保护和等待原因。不得删除原账本来解锁。隔离回归见 [restart_recovery.py](test/restart_recovery.py)，仅限独立容器、ROS 域 197、LOCALHOST。

```bash
ros2 launch zkxs_task_executor task_executor.launch.py
```

地图编排由 `enable_map_management: true` 启用，`map_root` 与栅格和网关指向相同目录。无先验图须先由可信车内启动方发布有效会话和栅格。当前不包含启动新建图或从有图切回无图的外部操作。旧版单点任务日志可读取，执行器保存时升级为 schema 2。升级时网关、执行器与车内测试客户端须一起构建。

新初始位姿至少要有两帧提交后的配准扫描，且可按各自的采集时间查询车体和雷达变换。连续跟踪需要 500 ms 内的车体 TF、1 s 内的融合位姿，以及 2 s 内至少一帧时间匹配的配准扫描。代价地图、安全反馈和停稳仍独立校验。

配置和 launch 为独立入口。主 launch 保持待命。真车验收需接通真实轮速停稳等硬件反馈，并验证最坏停车延迟。

## P2 视觉功能 ROS 接口

网关调用 `/zkxs_task_executor/set_vision` 的 `SetVision`，并从 `~/vision_state` 读取 `VisionView`。Task 在新鲜本车租约、底盘健康和互斥业务条件下受理。切换先发布新代 `NONE`，再向 Vision 发停机命令。匹配的 `STOPPED`、仲裁锁零和随后采到的底盘停稳同时成立，才发启动命令。只有启动命令对应的 `READY` 才可授予新一代 `VISION`。失租、急停、对端失联或仲裁撤权会取消运行许可。

| 方向 | 话题 | 约定 |
| --- | --- | --- |
| Task → Vision | `/vision/control/command` · `VisionCommand` | QoS reliable / volatile，深度 1，活动时约 10 Hz。校验 `vehicle_id` 和 `stamp`。`controller_id` 每次 Task 进程启动时重新生成，同进程的 `generation` 在每次停机或启动时递增。重复相同代命令只续心跳。ID 为 0 停全部本车 Visual 功能及未完成启动；正 ID 启动对应功能，`authorization_epoch=0` 时不得发速。对端须拒绝旧控制器/旧代及超龄命令，失去活动命令心跳超过 350 ms 时停止发布速度并结束运行。 |
| Vision → Task | `/vision/control/status` · `VisionEndpoint` | QoS 同上，建议 20 Hz。持续报告本车 ID、进程唯一 `endpoint_id`、当前支持的功能 ID 列表及命令的 `controller_id` / `generation`。停机完成回 `STOPPED` 与 ID 0。READY 报告本命令请求的正 ID，且无需等待速度授权。启动失败报 `FAILED`。停机回执须确认旧实例和所有在途启动已结束或不可再发布。Task 丢弃错代回执，500 ms 无有效心跳即撤权。 |
| Vision → 仲裁器 | `/vision/cmd_vel` · `AuthorizedTwist` | 由可核实正在运行的实例发布。只有匹配 Task 命令中的非零 `authorization_epoch` 和现有 `SpeedAuthorization` 才能发速。每新授权首条 `seq=1`，同授权递增，使用原采集时间，丢弃旧运行实例结果。 |

切换、等待停止或等待 READY 超过 5 秒会报告失败。停止未确认时 Task 继续发停机和 NONE，其他运动入口保持互斥。对端回归并回报当前停止代后，仍要重新确认锁零和底盘停稳，随后才释放互斥；原目标不会续跑。Task 重启看到对端残留运行或仲裁仍报 VISION 时发新的停机代，新的 Vision 功能仍由终端显式请求。

## Fixed route connection and recovery

Track uses the original map binding and operator lease across all legs.
A start more than 0.12 m from the confirmed route cursor needs a separate
GridBased plan. Entry distances above 2 m are rejected. Each connector runs
as a separate FollowPath goal. The next leg requires the previous result,
revoked motion authority, a new standstill sample and a fresh map pose
within 0.17 m of the checkpoint. The outer task deadline still applies.

After FollowPath errors 104 or 106, one bypass per attempt can rejoin
1.60 m ahead on a nearly straight span, leaving at least 0.35 m to the end.
The connector must remain inside the bounded corridor checked in route.cpp.
Corners, lack of a valid plan and repeated blocks leave the route blocked.
There is no direct reverse command. After an emergency stop the operator
must explicitly resume. Connector feedback cannot consume original path
progress. During tracking, fresh TF motion bounds forward progress to a
short ordered arc so vertices missed at bends do not freeze the cursor.
