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
| `/zkxs_task_executor/teleop`、`/teleop/cmd_vel` | 启用 `enable_teleop` 后，执行器校验租约、会话、序号、命令时效及幅度，再将 App 摇杆指令以 `AuthorizedTwist` 转发给仲裁器。启动会话需已停稳及当前没有导航交接、地图操作或其他速度授权。释放、失租、超时、急停或底盘不可用会撤销 `TELEOP` 授权。 |
| `/navigate_to_pose`、`/navigate_through_poses` | 官方 Nav2 Actions。车内 `map`，单位米和弧度，使用各自的默认行为树。多点目标顺序保留。 |
| `/zkxs_task_executor/begin_map_job` | `BeginMapJob`。校验车号、控制租约、版本以及导航任务占用。协调成套地图保存、加载和 `/initialpose`。 |
| `/task_executor/map_view` | `MapView`。发布当前地图作业、运行模式、绑定及可供网关编码的栅格时间戳。 |

持续跟随启动一个带 `config/fleet_follow.xml` 的 Nav2 NavigateToPose Goal。执行器通过车内 `/goal_update` 更新本车目标，BT 以 2 Hz 重规划。该话题限执行器写入。与普通单车任务不同，持续跟随依赖活动租约和新鲜参考。执行器用 20 ms 的单调时钟检查周期监测本地截止时间，超期或失租后撤权、取消 Nav2 Goal，并等待仲裁与底盘确认停稳；已过期的 UPDATE 无法续期。恢复必须带新的有效参考。进程重启后沿用任务日志的人工恢复边界。

请求 `request_id` 为 UUID。以主体、车辆和请求 ID 持久保存受理结果，同键同负载返回原结果，同键异负载返回 `ID_CONFLICT`。任务 ID 随受理生成，恢复保持原 ID 并增加执行代次。多点从已确认前缀之后的剩余位姿恢复，原始目标序列保留。尝试再次下发旧 Goal 的回调按任务 ID 与执行代次隔离。已受理的任务在终端租约失效后可继续，本车安全与就绪失效立即撤销速度授权。

取消时进入 `CANCELING`，并等待 Nav2 Goal 终态（包括迟到受理后再取消）、仲裁确认更高代次已锁零，以及锁零确认之后的新鲜停稳反馈。超时仍保持锁零并报告 `STOP_UNCONFIRMED`。遥控器急停由仲裁器独立锁零，执行器保留业务任务并进入 `WAIT_ESTOP`。通过受控入口调用已有 `/control/reset_estop_checked`，随后显式恢复任务。恢复会重新校验地图绑定、旧 Goal 结束、新鲜停稳和本地就绪，再提交下一代 Goal。导航的速度和避障由 Nav2 负责，固定路线进度继续读取新鲜车体 TF。

任务及幂等受理记录存于 `state_file`，保留窗口 24 小时，最多 4096 条。未结束的任务在执行器重启后进入 `RECOVERY_REQUIRED`。现有 ROS Action 客户端无法确认上个进程的 Goal 已结束，因此保持无运动授权。工程恢复需要先确认旧导航 Goal 和所有恢复行为结束、仲裁已锁零、车辆实际停稳，然后离线归档该日志并以新日志恢复接入。在途任务的自动接管留待后续实现。

```bash
ros2 launch zkxs_task_executor task_executor.launch.py
```

地图编排由 `enable_map_management: true` 启用，`map_root` 与栅格和网关指向相同目录。无先验图须先由可信车内启动方发布有效会话和栅格。当前不包含启动新建图或从有图切回无图的外部操作。旧版单点任务日志可读取，执行器保存时升级为 schema 2。升级时网关、执行器与车内测试客户端须一起构建。

新初始位姿至少要有两帧提交后的配准扫描，且可按各自的采集时间查询车体和雷达变换。连续跟踪需要 500 ms 内的车体 TF、1 s 内的融合位姿，以及 2 s 内至少一帧时间匹配的配准扫描。代价地图、安全反馈和停稳仍独立校验。

配置和 launch 为独立入口。主 launch 保持待命。真车验收需接通真实轮速停稳等硬件反馈，并验证最坏停车延迟。
