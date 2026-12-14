# zkxs_nv12_frame

Linux 同机可信进程之间传递完整 NV12。相机负责分配与 VIC 同步，本包不依赖 Jetson SDK。CPU 读者和编码器只读已领取的槽。使用 C++20，ROS 侧通过 find_package(zkxs_nv12_frame REQUIRED) 链接 zkxs_nv12_frame::pool 或含消息适配的 zkxs_nv12_frame::descriptor。

## v2 契约

- 两端共享受限目录和同一 UID，使用单实例 Unix SOCK_SEQPACKET。目录只挂载给可信进程。socket 和锁文件模式 0600。SO_PEERCRED 检查同 UID，不提供不可信客户端隔离。读者协议约束为只读，CPU 映射使用 PROT_READ，SCM_RIGHTS 不会收窄原始 DMA-BUF 本身的权限。
- 单槽一枚独立 DMA-BUF，NV12 pitch-linear，两面有独立字节偏移和步长，宽高为可见像素，声明实际色彩矩阵及范围。禁止将 block-linear 当线性传入。每个新连接一次传输 1 至 16 枚 FD 及静态描述。每槽导入元数据最长 2048 字节，可全部省略。生产端自行序列化已验证的导入字段，不传进程内地址、句柄或 FD 数字。读取端必须校验导入版本、尺寸、布局，以实际接收的 fd 重建。握手固定上限 33096 字节，常规控制包 264 字节，同主机 Linux ABI。拒绝截断、错误版本、错数量和越界请求。
- 用 Producer(path,format,fds,2,1000,metadata) 建池。构造复制 FD，原生分配的生命周期由调用方负责。单独定时泵 service()，建议 1 ms。生产者方法可并发调用，析构前先停泵。无读者时可停止转换。reserve() 无空槽返回空并累计 full。完成 VIC 写入与同步后调用 publish(slot,seq,stamp_ns)，seq 在池内正数递增，时间戳为原相机 ROS 采集时间。失败且已确认没有在途写入才可 cancel(slot)。
- 使用 descriptor.hpp 的 describe(format,frame) 发 /camera/color/nv12/frame，Best Effort、Keep Last 2。读者先 connect(path)，在回调中使用 claim_frame(reader,descriptor) 复核全部字段并申请当前最新帧。空返回即丢本通知，不补读其它帧。孤立探针可用 acquire() 主动读取最新帧。旧描述或通知丢失不占槽。生产端只在成功发送授权后为该连接持有引用。上限 8 个连接，每连接默认 2 帧在途。skipped 统计相邻成功领取序号之间的缺口，可能包含相机源自身跳号。
- 每个 Reader 由单线程管理。异步任务要由同一所有者收集完成事件。先检查 holds(frame)，再使用 fd(slot)、metadata(slot)。它们都是借用，导入与异步操作结束前不得 disconnect 或重连。CpuView 构造映射并执行 DMA_BUF_SYNC_START，成功 finish() 执行 END 并解除映射。GPU 必须等事件完成，NVENC 必须等输入缓冲 DQBUF。全部成功后才 release(frame)，返回 true 仅表示归还请求已发送，回收数看生产端 released。
- 无法确定同步完成时断连，不发送归还。超时或进程崩溃，生产者隔离该连接未归还的槽直到整池退出，不再写入。相机重连、隔离过多时由上层停止旧池，使用全新分配重建，禁止复用可能仍被硬件读取的旧分配。新池随机生成 generation，旧连接或迟到归还不能解锁新帧。消费端在 connected() 为假时先结束原异步操作及导入，再重连。活跃帧的时效检查和功能代次仍由业务层负责。

## 隔离验证

```bash
cmake -S . -B /tmp/nv12-build -DZKXS_NV12_STANDALONE=ON -DBUILD_TESTING=ON
cmake --build /tmp/nv12-build -j3
ctest --test-dir /tmp/nv12-build --output-on-failure
# Jetson 实际缓冲，按可见行分别计算 Y、UV 校验值
/tmp/nv12-build/nv12_reader /run/zkxs-camera/nv12.sock 120
```

nv12_memfd_writer 仅用于合成对照，启动参数为 socket 路径。另起两个 nv12_reader，分别传入同一路径及 12 0 --test-memfd。该模式不做真实 DMA-BUF 同步。探针逐行校验有 CPU 成本，不能用于判定生产性能。
