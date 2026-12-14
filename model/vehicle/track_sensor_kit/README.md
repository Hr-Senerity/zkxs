# track_sensor_kit

传感器相对 `base_link` 的安装外参统一维护在 [track_sensor_kit.urdf](urdf/track_sensor_kit.urdf)。启动时，`robot_state_publisher` 读取这份 URDF，并将固定关节的变换发布到 `/tf_static`。

| 传感器 | 子坐标系 |
| --- | --- |
| RoboSense Airy | `rslidar` |
| C 板 IMU | `imu_link` |
| Orbbec Gemini | `camera_link` |

当前三组外参沿用 OmniFleet 提交 `e0ee21a` 的参考值。相机在参考车上挂在雷达下，本包将两段变换合成为 `base_link → camera_link`。[上游 URDF](https://github.com/TerryHank/omnifleet-Robot/blob/e0ee21a3f83f0c4e725f857c0456ffd10fae6fbc/src/vehicle/omnifleet_description/urdf/omnifleet_t2.urdf)

Airy 内置 IMU 经 `date_adapter` 校正后使用 `rslidar`。C 板 IMU 的驱动使用 `imu_link`。Orbbec 驱动发布 `camera_link` 下的光学和流坐标系。更改 Orbbec 的 `camera_name` 时，把 URDF 中相机的 link 名称及对应关节的 child 同步改为新名称加 `_link`。

标定后，直接修改对应固定关节的 `<origin xyz="..." rpy="..."/>`。`xyz` 表示传感器原点在 `base_link` 中的位置，单位为米，正方向依次为车体前、左、上。`rpy` 依次表示绕固定 X、Y、Z 轴的滚转、俯仰和偏航角，单位为弧度。

```bash
COLCON_DEFAULTS_FILE="$PWD/docker/robot_core/colcon-defaults.yaml" colcon build --packages-up-to track_sensor_kit
source install/robot_core/setup.bash
ros2 launch track_sensor_kit track_sensor_kit.launch.py
```

## TODO

- [ ] 复核 URDF 尺寸，对照实车测量值检查各传感器相对 `base_link` 的安装位置。
