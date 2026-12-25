# 相机参数服务

车型启动的相机驱动直接实现这两个 ROS 2 服务，Gateway 只依赖公共服务类型。接口升级时要一起重编公共包、驱动和 Gateway。图像、深度和 [NV12 帧池](../aether_nv12_frame/README.md) 不经过这些服务。

| 服务 | 类型 | 语义 |
| --- | --- | --- |
| `/camera/p1_rgb_state` | [GetRgbState](srv/GetRgbState.srv) | 空请求。成功时从 `data` 读取 JSON，失败时读取 `message`。 |
| `/camera/p1_rgb_apply` | [ApplyRgb](srv/ApplyRgb.srv) | `data` 传 JSON，必填 `enabled`、`exposure`、`gain` 和非空字符串 `p1_token`。按能力可另带 `white_balance`。 |

状态的 `values` 只含 `enabled` 布尔值及曝光、增益两个设备整数。数值不可用时返回 `null`。读取端应检查顶层的 `stream_active`、`preview_only`、`driver_dependencies`、`nv12_readers` 和 `auto_exposure`。曝光和增益范围分别由 `exposure_bounds` 和 `gain_bounds` 提供，格式为含上下界的整数对。白平衡使用独立的顶层 `white_balance`、`white_balance_bounds`、`auto_white_balance`，缺少能力时不可写。Aether Pilot V1 的三个可调字段保持不变。

数字控制项传 `null` 表示不修改。只在启用彩色、设备支持读写且对应自动模式明确关闭时接受范围内的整数。依赖彩色流的深度对齐、彩色点云、D2C 查看器或活跃共享读者会阻止关流。驱动对实际写入逐项回读，失败时尝试回滚。调用方须重新读状态，确认 `p1_applied_token` 与本次请求一致、实际取值符合预期、流状态已生效。不能凭服务调用成功判定设备生效。
