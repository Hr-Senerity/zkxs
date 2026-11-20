# track_sensor_kit

`track_sensor_kit` 描述传感器相对 `base_link` 的安装外参。启动时，根据 YAML 为启用的传感器生成 URDF fixed joint，由 `robot_state_publisher` 发布到 `/tf_static`。

| 传感器 | 子坐标系 |
| --- | --- |
| RoboSense Airy | `rslidar` |
| 独立车载 IMU | `imu_link` |
| Orbbec Gemini | `camera_link` |

默认配置启用三项外参，数值来自 OmniFleet `main` 的固定提交 `e0ee21a`。原 URDF 中相机挂在雷达下，`track_sensor_kit` 将 `base_link → rslidar → camera_link` 合成为 `base_link → camera_link`，平移为 `[0.009, 0, 0.15]` 米，旋转为零。 [上游 URDF](https://github.com/TerryHank/omnifleet-Robot/blob/e0ee21a3f83f0c4e725f857c0456ffd10fae6fbc/src/vehicle/omnifleet_description/urdf/omnifleet_t2.urdf)

Airy 内置 IMU 经 `date_adapter` 校正后使用 `rslidar`。独立车载 IMU 接入时，`frame_id` 需与驱动一致。Orbbec 驱动发布 `camera_link` 下的光学和流坐标系。Orbbec 的 `camera_name` 改变时，把对应的 `frame_id` 改为同名加 `_link`。

`xyz_m` 为子坐标系原点在 `base_link` 中的 `[x, y, z]`，单位为米。`rpy_rad` 为绕固定 X、Y、Z 轴的 `[roll, pitch, yaw]`，单位为弧度。`base_link` 的 +X、+Y、+Z 分别朝车体前、左、上。上车前请核对本车安装位置、朝向和驱动的 frame 名。如果安装与参考车不同，复制 [默认外参](config/sensor_extrinsics.yaml)，用本车校验值覆盖，或把暂未确认的传感器设为 `enabled: false`。

```bash
COLCON_DEFAULTS_FILE="$PWD/docker/robot_core/colcon-defaults.yaml" colcon build --packages-up-to track_sensor_kit
source install/robot_core/setup.bash
ros2 launch track_sensor_kit track_sensor_kit.launch.py
# 使用单独校验的本车外参
ros2 launch track_sensor_kit track_sensor_kit.launch.py extrinsics_file:=/path/to/vehicle_extrinsics.yaml
```

## TODO

- [ ] 复核 URDF 尺寸，对照实车测量值检查各传感器相对 `base_link` 的安装位置。
