# Foxglove Bridge · Core 只读构建

Core 的 colcon 工作区编译本包。镜像只提供 Jazzy、C++20 工具链与系统依赖。启动由 [scripts/foxglove.sh](../../../scripts/foxglove.sh) 手动管理，命令为 `start`、`status`、`stop`。默认关闭，固定监听 `127.0.0.1:8765`，远程调试使用受信任的 SSH 本地转发。此端口没有应用层认证，须限制宿主本地访问。

## 来源和许可

- [Foxglove ROS 3.6.3](https://github.com/foxglove/foxglove-sdk/tree/75c8abe7478a5a265a17d1dbcf0e1b69d2fed540/ros/src/foxglove_bridge)，标签 `ros-v3.6.3`。本次下载 [源码归档](https://codeload.github.com/foxglove/foxglove-sdk/tar.gz/refs/tags/ros-v3.6.3) SHA-256 为 `c3fe5eb142f79cc5c3ed693baeb3f05dd53673ddc1f7eb61967e1974a6201d43`。仅复用上游 `src/message_definition_cache.cpp` 和 `include/foxglove_bridge/` 下的 `message_definition_cache.hpp`、`utils.hpp`，负责 ROS 消息定义解析。
- [Foxglove C++ SDK 0.30.2](https://github.com/foxglove/foxglove-sdk/releases/tag/sdk%2Fv0.30.2) 的 Linux GNU aarch64、x86_64 原始发行 ZIP 随仓保存。[SHA256SUMS](vendor/SHA256SUMS) 与上游该版 [CMakeLists.txt](https://github.com/foxglove/foxglove-sdk/blob/75c8abe7478a5a265a17d1dbcf0e1b69d2fed540/ros/src/foxglove_bridge/CMakeLists.txt) 一致。两份上游项目均为 Foxglove Technologies Inc 的 [MIT 许可](LICENSE)，随包安装保留。
- 定制节点、构建与启动管理由本项目维护。配置阶段只校验并展开目标架构原包，在本地将 C++ 包装源码和预编译的静态 C 库链接为 `libaether_foxglove_sdk.so`，关闭 Remote Access，不安装或使用压缩包内的通用动态库。构建不下载、打补丁或查找系统 Bridge。

## 可见范围与验证

[节点](src/bridge.cpp) 对同一个固定列表作逐字节精确匹配，连接图只暴露这些话题的发布和订阅关系。只向客户端发送 CDR 及其 ROS 2 消息定义。无客户端发布、服务、参数或资源访问入口。拒绝命令行覆盖与重映射。同一话题出现多个类型时取消该通道。

每个订阅中的话题共用一个 DDS 读者。普通流为 Best Effort，所有发布者均有持久历史时请求 Transient Local，并在全部可靠时请求 Reliable。QoS 变化重建读者。持久话题按发布者保留最后一帧供另一终端晚订阅，最后一个订阅取消或断开时释放读者和缓存。无需求的通道不创建 DDS 读者。计时器每 100 ms 检查需求，有客户端时每 500 ms 更新图。

私有目录为 `install/robot_core/foxglove_bridge/lib/foxglove_bridge`。链接安装时实际 ELF 同在 `build/robot_core/foxglove_bridge`。入口检查三件套的本次构建摘要、构建标识、动态依赖解析、运行进程映射和监听归属。缺件、外部同名库、端口冲突均须拒启。摘要用于发现混装，不能代替可信源码与部署权限。

升级时须同步审核上游来源和许可、更新归档与摘要、变更构建标识，并在断网隔离域复核名单正反例、拒写、晚到订阅、断连释放、库路径、单实例及停止。禁止绕过失败回退到系统版。
