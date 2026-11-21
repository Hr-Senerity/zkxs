# V1 车端网关

`model/Connect/zkxs_vehicle_gateway` 在 `robot_core` 内提供 Android、PC 和本机界面共用的车辆身份、任务租约和状态。独立 HTTPS/WSS 进程按配置监听一个或多个车端地址。车内 ROS adapter 发布 `/task_executor/control_lease`，调用 `/zkxs_task_executor/mutate`、`/zkxs_task_executor/get`，订阅任务和就绪状态、仲裁、安全和里程计。现有任务执行器负责 Nav2 Goal，现有仲裁器决定速度输出。

| 外部入口 | 用途 |
| --- | --- |
| `_zkxs-robot._tcp.local.` | 宿主 Avahi 在本链路发布，TXT 含 `id`、`api=1`、`name`。不同网口上的候选按认证后的车号和证书身份去重。 |
| `POST /api/v1/pair`、`POST /api/v1/session/refresh` | 一次性配对、访问和刷新凭据。 |
| `GET /api/v1/state`、`WSS /api/v1/events` | 全量快照、事件游标、重放、心跳和新鲜位姿、车速。 |
| `POST /api/v1/control/leases`、`/{lease_id}/renew`、`/{lease_id}/release` | 两个入口共用单租约，取得或释放变更控制 revision，正常续期保留 revision。租约过期只撤销后续远程写权限，本地任务仍受车内就绪和安全链约束。 |
| `POST /api/v1/tasks`、`GET /api/v1/tasks/{task_id}`、`POST /api/v1/tasks/{task_id}/cancel` | 单点导航、查询和取消。拒绝旧租约或错误坐标绑定。坐标代次改变也会推进控制 revision，覆盖同一地图版本重新加载的情况。 |

地图预览为 `false`，媒体档位为空。编队、其它任务、遥操作、远程急停复位和任务恢复留待后续，急停等待状态仍随任务上报。网关状态使用定位/导航就绪、底盘和实际里程计反馈，来源过期显示未知。此包暂不提供告警管理。生产 ROS 写权限仍需由车端网络或 DDS 策略限制。

## 独立启用

1. 为容器用户准备 owner-only 身份目录，放置车辆 `certificate.pem` 和 `private-key.pem`，私钥权限 `0600`。正式证书、私钥、配对凭据和 SQLite 状态留在车端。默认 `/workspace/zkxs/maps/vehicle_gateway` 已被 Git 忽略。证书或车号变化会拒绝复用原数据库，需要现场重新建立信任。
2. 在已有 core 环境加载 `install/robot_core/local_setup.bash`。启动 `ros2 launch zkxs_vehicle_gateway gateway.launch.py params_file:=/path/to/gateway.yaml`。默认只监听回环。部署 LAN 时在 `bind_addresses` 明确填写同一台 NX 的各个入口，保证 Avahi 广播接口与 HTTPS 可达入口一致。
3. 在 NX **宿主**启用 Avahi 后，单独运行 `bash model/Connect/zkxs_vehicle_gateway/scripts/publish_discovery.sh <vehicle_id> <port> <name>`。部署时先启动 HTTPS，再启动发现发布；关闭顺序相反。在哪些接口发现由宿主 Avahi 配置决定，应用容器无需访问 D-Bus。
4. 操作者在本地安全终端运行 `ros2 run zkxs_vehicle_gateway gateway_identity.py --directory /absolute/identity pair --terminal <id> --address https://<host>:<port>`。默认签发只读配对票，现场授予任务写权限时加 `--role operator`。本地命令输出二维码所需的车号、地址、叶证书 SHA-256 指纹和一次性票据。终端先验证 TLS 身份，再发送票据。撤销用 `revoke --terminal <id>`，会使该终端凭据和租约失效。

网关将票据和令牌以散列形式存储。SQLite 持久记录资源计数、已受理写入和发送给执行器前的任务意图。重启会清除活动租约、产生新 WSS 事件代次，同时保留终端会话和幂等记录。重试会用执行器的只读 `lookup_only` 确认上次是否受理，失效租约不能凭旧意图启动新任务。修改了内部 `MutateTask.srv`，执行器、网关与内部 ROS 测试客户端须由同一提交重新构建。外部 JSON 接口未引入该字段。

## Jetson 隔离验收

在既有 core 容器源目录内执行。使用独立安装路径，底盘与生产 Nav2 保持停用。

```bash
source /opt/ros/jazzy/setup.bash
source install/robot_core/local_setup.bash
root=/tmp/zkxs-gateway-check
install -d -m 700 "$root"
printf '{}\n' > "$root/defaults.yaml"
export COLCON_DEFAULTS_FILE="$root/defaults.yaml" CMAKE_BUILD_PARALLEL_LEVEL=2
colcon --log-base "$root/log" build --executor sequential \
  --base-paths model/Connect/zkxs_vehicle_gateway model/control/zkxs_velocity_arbiter model/Connect/zkxs_task_executor \
  --build-base "$root/build" --install-base "$root/install" \
  --packages-select zkxs_velocity_arbiter zkxs_task_executor zkxs_vehicle_gateway \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source "$root/install/local_setup.bash"
export ROS_DOMAIN_ID=189 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1
python3 model/Connect/zkxs_vehicle_gateway/test/live_gateway.py \
  --directory "$root/run-$(date +%s)" --bind <NX_LAN_IP> --port 18443 --hold-after-s 60
```

脚本生成私有测试证书和临时状态，启动测试实例和模拟 Nav2、里程计、就绪及安全数据。另在 Jetson 宿主执行 `bash model/Connect/zkxs_vehicle_gateway/scripts/publish_discovery.sh zkxs-gw-check 18443 'Gateway validation'`。在**同网段另一台机器**单独验证 mDNS 解析与监听端口可达性。

```bash
python3 model/Connect/zkxs_vehicle_gateway/test/discover.py \
  --interface-ip <CLIENT_LAN_IP> --vehicle zkxs-gw-check \
  --expect-address <NX_LAN_IP> --expect-port 18443
```

结束后停止测试发现进程。独立保存测试输出和代码版本，删除临时测试私钥或用 owner-only 目录保留到本轮结束。正式双网及真实底盘留待现场验收。
