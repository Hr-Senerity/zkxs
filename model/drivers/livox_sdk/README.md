# MID-360S 组件

Core 通过 `livox::Mid360sComponent` 加载 `livox_sdk`。设备 launch 传入 `config_path`、`host_interface`、`point_cloud_topic`、`imu_topic`，四项均为启动时只读参数。单包默认配置见 [mid360s.yaml](config/mid360s.yaml)。选型配置与实际部署网口按车型核对。

## 网络与恢复

- 只使用具有 `192.168.1.50/24` 地址、启用广播的唯一工作网口。非空 `host_interface` 还必须匹配网卡名。独立雷达网络由部署环境提供。
- 按 [SDK2](vendor/README.md) 的 UDP 56000 协议发出查询，收齐一秒窗口内同网段、同接口、同序号且校验通过的应答。空 SN 只接受唯一 MID-360S。若指定 SN，必须匹配该机。冲突、型号或 SN 不匹配都会报告并重试。
- SDK2 只读取匿名临时文件中的单 IP 白名单。控制、状态、点云、IMU、日志的接收端口依次为 56101、56201、56301、56401、56501，默认关闭设备日志收集。SDK2 的后续发现、控制及数据 socket 也绑定专口。运行期间若同 IP 身份变化，或出现第二个符合条件的设备，停止接收并重新发现。
- 发现应答和控制报文保留协议 CRC 校验。点云与 IMU 沿用 SDK2 的数据分发行为，数据包 CRC32 为零或不匹配均不单独触发拒收。仍校验来源、设备身份、端口、版本、长度、类型、点数和时间格式。诊断中的 `invalid_packets` 不代表载荷 CRC 错误数。
- SDK2 进程内只有一个实例。等待工作模式、笛卡尔高精度输出和 IMU 使能应答后才发布。启动超过 12 秒未收齐两路，或已发布的一路中断超过 1 秒，回收 SDK 线程和缓存后重新发现。驱动状态单独发布到 `/diagnostics`，名称为 `livox_sdk/device`，硬件标识为 `livox_mid360s`。整链路状态仍由 launch 和下游过滤、IMU 适配组件判断。

## 数据约定

- [MID-360 系列协议](https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/mid360/livox_eth_protocol_mid360.html) 的类型 1 使用每包 96 个毫米坐标点。组件按约 100 ms 分组，`/lidar/points_raw` 使用 Best Effort，深度 2。小端 XYZIRT 每点 26 字节，XYZ 为米，强度保留反射率。按 [Livox ROS 驱动](https://github.com/Livox-SDK/livox_ros_driver2/blob/master/src/comm/pub_handler.cpp) 的 MID-360S 规则，ring 为包内序号模 4 的逻辑线号，不能作为固定仰角。原始点保留零距离占位，车身 Box 在公共过滤器中处理。
- 点云 header 取首包首点，timestamp 为 FLOAT64 绝对 ROS 秒。包内第 i 点相对首点的纳秒数为 `time_interval × 100 × i / 95`。IMU 类型 0 每个消息只读一个样本，不应用点间隔。`/lidar/imu_raw` 使用 Reliable，角速度 rad/s，线加速度从 g 乘以 9.80665 转为 m/s²，无姿态估计。两路沿用安装帧 `lidar_link`，不套用 Airy 校正。
- 两路共享时基。未同步时以启动计数映射到 ROS 接收时钟，按一秒内最小传输延迟样本缓慢修正偏移。PTP、GPS 同步时直接使用设备纳秒时间。时间源切换或与 ROS 时钟偏差大于 500 ms 触发重连。相同流的倒序、重复样本不发布。

## 离线验证与实车边界

在 Jazzy 中使用 `colcon build --packages-select livox_sdk` 和 `colcon test --packages-select livox_sdk`。发现测试使用合成 ACK。会话测试仅在测试可执行文件中将 SDK2 数据报重定向到匿名 Unix socket 对，验证控制应答、数据回调、身份变化及重连。真实设备的固件兼容、IMU 轴向和时间同步、实测点云完整性、断电恢复与换装回切需按 PT 计划验证。
