# date_adapter

源自 [OmniFleet 的 omnifleet_sensor_processing](https://github.com/TerryHank/omnifleet-Robot/tree/e0ee21a3f83f0c4e725f857c0456ffd10fae6fbc/src/sensing/omnifleet_sensor_processing)。保留原 `package.xml` 的 MIT、Apache-2.0 许可声明。IMU 旋转回归测试来自同一快照的 `omnifleet_localization/test/airy/test_imu_rotation.cpp`。

包内提供 Airy IMU 转换（含 `airy_imu_adapter_buffered`）、点云过滤与去畸变、雷达速度估计、时钟守卫、USB 相机和高度筛选工具。原 `config/airy_imu_calibration.yaml` 的外参、比例和零偏来自 OmniFleet 104，仅供参考。默认 IMU 输入 `/rslidar_imu_data`，输出 `/rslidar_imu_data_corrected`。使用前按本车实测配置。

`nav_cloud_deskew` 保留原车命名空间约定，运行需要匹配的 `OMNIFLEET_ROBOT_ID`、TF 和 IMU／里程计话题。时钟守卫依赖可用的 `timedatectl`，适合宿主侧按需使用。所有工具均为独立入口，由需要它们的流程显式启动。
