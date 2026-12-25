# RANGER MINI 3.0（mini3.0）传感器外参 · ranger_mini_sensor_kit

本包来自 Nav2 分阶段联调归档，本次包版本为 `0.1.2`。负责通过 `robot_state_publisher` 发布固定变换，雷达驱动和点云处理由项目相应节点负责。

[MINI 启动策略](../../launch/ranger_mini_launch/robot_core/config/startup.yaml)将 Sensor Kit、底盘和雷达设为手动，相机禁用。[底盘配置](../../launch/ranger_mini_launch/robot_core/config/devices/ranger_mini_sdk.yaml)保留 SocketCAN 只读，静态 TF 或回放通过不能作为实车转向、制动或导航验收。

## 本车 Airy 安装记录

[现行 Xacro](urdf/ranger_mini_sensor_kit.urdf.xacro) 发布 `base_link → lidar_link`。原[单雷达候选 URDF](urdf/rm3_airy_review.urdf) 与同目录静态 URDF 保留历史帧名，仅供追溯。车辆前方为 X 正向、左方为 Y 正向、上方为 Z 正向。

| 参数 | 值 | 依据 |
|---|---|---|
| X | 0.312 m | 轴距 0.494 m 的一半加前轴前方 0.065 m |
| Y | 0 m | 支架位于车身中线 |
| Z | 0.630 m | 现场量至底座安装面 |
| 横滚、俯仰、偏航 | 0.021813、−0.002260、0 rad | 候选姿态，偏航使用安装方向初值 |

底座高度和点云原点的关系、独立方向基准均应结合安装记录核对。内置 IMU 的数据旋转配置见[MINI 的 date_adapter.yaml](../../launch/ranger_mini_launch/robot_core/config/function/date_adapter.yaml)，避免重复旋转。旧占位 URDF 和候选 URDF 仅保留在源码中用于追溯。安装产物使用 [车型 Xacro](urdf/ranger_mini_sensor_kit.urdf.xacro)，只生成这一条候选变换。未提供相机或 MID-360S 安装数据，不发布相应外参。

## 单独核对静态 TF

确认无其他节点发布同一变换后，车型的 `sensor_kit` 入口与独立的 `ranger_mini_sensor_kit.launch.py` 均通过同一资源锁加载 Xacro，支持 `lidar_model:=rs_airy`。不可用旧 `urdf` 参数覆盖安装配置。实际车辆启用导航前须重新测量并核对点云原点、方向、车身滤框和转向扫掠范围。
