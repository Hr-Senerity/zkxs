# RANGER MINI 3.0（mini3.0）传感器外参 · ranger_mini_sensor_kit

本包来自 Nav2 分阶段联调归档，本次包版本为 `0.1.2`。负责通过 `robot_state_publisher` 发布固定变换，雷达驱动和点云处理由项目相应节点负责。

## 本车 Airy 安装记录

[单雷达候选 URDF](urdf/rm3_airy_review.urdf) 仅定义 `base_link → rslidar`。车辆前方为 X 正向、左方为 Y 正向、上方为 Z 正向。

| 参数 | 值 | 依据 |
|---|---|---|
| X | 0.312 m | 轴距 0.494 m 的一半加前轴前方 0.065 m |
| Y | 0 m | 支架位于车身中线 |
| Z | 0.630 m | 现场量至底座安装面 |
| 横滚、俯仰、偏航 | 0.021813、−0.002260、0 rad | 候选姿态，偏航使用安装方向初值 |

底座高度和点云原点的关系、独立方向基准均应结合安装记录核对。内置 IMU 的数据旋转配置见启动包的 `date_adapter.yaml`，避免重复旋转。默认 URDF 带有 `RM3_UNMEASURED` 标记，入口会拒绝发布占位外参。

## 单独核对静态 TF

在加载项目工作区、确认没有其他节点发布相同变换后，显式选择随包安装的候选文件。

```bash
kit=$(ros2 pkg prefix --share ranger_mini_sensor_kit)
ros2 launch ranger_mini_sensor_kit ranger_mini_sensor_kit.launch.py urdf:="$kit/urdf/rm3_airy_review.urdf"
```

入口在存在 `zkxs_device_launch` 时申请 `sensor_kit` 资源锁。联合启动时由 `ranger_mini_debug.launch.py` 传入同一 URDF，不重复启动本入口。
