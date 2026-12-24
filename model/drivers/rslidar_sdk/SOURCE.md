# RoboSense Airy 来源与接入

**当前 Track 接入**　[车型入口](../../launch/track_launch/README.md) 在 `lidar_pipeline` 内直接加载本驱动和过滤器。Airy 使用 `/lidar/points_raw`、`/lidar/imu_raw`。开启 `imu_acceleration_si` 后驱动已将 g 换算为 m/s²，适配器保留轴向校正，倍率为 1。安装关系归 [Sensor Kit](../../vehicle/track_sensor_kit/README.md)。以下来源及独立启动说明沿用上游版本。

从 [OmniFleet 固定快照](https://github.com/TerryHank/omnifleet-Robot/tree/e0ee21a3f83f0c4e725f857c0456ffd10fae6fbc/src/sensing/rslidar_sdk) 导入 `rslidar_sdk` 和它自带的 `src/rs_driver`，两者标注版本为 1.5.20。上游分别为 RoboSense 的 [rslidar_sdk](https://github.com/RoboSense-LiDAR/rslidar_sdk) 与 [rs_driver](https://github.com/RoboSense-LiDAR/rs_driver)。采用同一 OmniFleet 快照中的完整源码树固定版本，保留 Airy 解码、时钟、降噪和 IMU 滤波补丁。许可见本目录及 `src/rs_driver` 的 `LICENSE`。

ROS 2 编译依赖同快照的 [rslidar_msg](../rslidar_msg) 和 libpcap、yaml-cpp。CMake 在构建目录生成 `rs_driver` 的配置及版本头。OmniFleet 的车端服务和频率切换脚本仅作为上游资料。

原 README 引用的手册和图片可在固定快照查阅。 [SDK 手册](https://github.com/TerryHank/omnifleet-Robot/tree/e0ee21a3f83f0c4e725f857c0456ffd10fae6fbc/src/sensing/rslidar_sdk/doc) · [rs_driver 手册](https://github.com/TerryHank/omnifleet-Robot/tree/e0ee21a3f83f0c4e725f857c0456ffd10fae6fbc/src/sensing/rslidar_sdk/src/rs_driver/doc)

`config/reference/` 保存原车配置。包括监听 IP、端口、分帧和机器人 104 的滤波值，供联调时对照。复制适合本车的参考 YAML 后，按实际网口、Airy 的目的 IP 和端口修改。Jazzy 的独立入口要求显式传入经复核的本车路径。

```bash
ros2 launch rslidar_sdk start.py config_path:=/absolute/path/to/this-vehicle-airy.yaml
```
