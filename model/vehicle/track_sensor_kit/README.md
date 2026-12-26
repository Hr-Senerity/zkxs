# track_sensor_kit

传感器相对 `base_link` 的安装外参只维护在 [track_sensor_kit.urdf.xacro](urdf/track_sensor_kit.urdf.xacro)。启动时按型号展开为内存中的 URDF，交给唯一的 `robot_state_publisher`，由它发布 `robot_description` 和 `/tf_static`。不写出生成文件，不需要每种组合一份 URDF。

| 传感器 | 子坐标系 |
| --- | --- |
| RoboSense Airy 或 Livox MID-360S | `lidar_link` |
| C 板 IMU | `imu_link` |
| Orbbec Gemini | `camera_link` |

整车启动通过 [车型入口](../../launch/track_launch/robot_core/launch/devices/sensor_kit.launch.py) 传入已校验的 `lidar_model` 和 `camera_model`。独立启动优先使用同名 launch 参数，其次读取 `AETHER_LIDAR_MODEL` 和 `AETHER_CAMERA_MODEL`，缺省值来自 [hardware.yaml](../../common/aether_device_launch/config/hardware.yaml) 的 `profiles.track.defaults`。仅允许该车型登记的型号。整车还要让 `AETHER_IMU_MODEL` 与雷达配套。C 板的 `imu_link` 不随雷达切换。

| ENV 选型 | 对应外参宏 | 说明 |
| --- | --- | --- |
| `rs_airy` | `lidar_rs_airy` | `rpy="0 0 3.14159265359"`，雷达 +X 朝车尾 |
| `livox_mid360s` | `lidar_livox_mid360s` | `rpy="0 0 0"`，雷达 +X 朝车头 |
| `orbbec_gemini_345lg` | `camera_orbbec_gemini_345lg` | 相机独立连接 `base_link` |
| `orbbec_gemini_336l` | `camera_orbbec_gemini_336l` | 复用 345Lg 安装位 |

两款相机只展开所选型号的一个宏。[Xacro](urdf/track_sensor_kit.urdf.xacro) 中 `base_link → camera_link` 平移为 `(0.009, 0, 0.15)` m，旋转为零。共用的是安装位置，光学帧与内参仍由各自设备提供。换装后须复核实际支架与相机坐标。

相机启动时将硬件表中的 `frame` 传给驱动的 `camera_link_frame_id`，使驱动从 `camera_link` 继续发布内部变换。默认设备 ID 仍为 `orbbec_camera`。彩色和对齐深度使用 `orbbec_camera_color_optical_frame`，应能在图像时间戳查询该帧到 `base_link` 的完整变换。

两款雷达的平移参考值均为 `xyz="-0.005 0 0.330"`。MID-360S 按正装配置零旋转，安装位置和朝向待实车复核。换装及回切时检查 `base_link → lidar_link` 的静态 TF、点云方向、雷达坐标系中的车身 Box 和定位结果。标定时只改对应型号的宏。设备 YAML 不保存安装外参。

原有三组外参沿用 OmniFleet 提交 `e0ee21a` 的参考值。相机在参考车上挂在雷达下，本包将两段变换合成为 `base_link → camera_link`。[上游 URDF](https://github.com/TerryHank/omnifleet-Robot/blob/e0ee21a3f83f0c4e725f857c0456ffd10fae6fbc/src/vehicle/omnifleet_description/urdf/omnifleet_t2.urdf)

[Track 启动策略](../../launch/track_launch/robot_core/config/startup.yaml)默认仅自动启动 Sensor Kit。静态 TF 可用不能证明底盘、雷达或相机已收帧。

两款雷达共用 `/lidar/points_raw`、`/lidar/points_filtered`、`/lidar/imu_raw` 和 `/lidar/imu`。内置 IMU 经适配后使用 `lidar_link`。Airy 使用[本车 IMU 旋转](../../launch/track_launch/robot_core/config/function/date_adapter.yaml)，MID-360S 由硬件表覆盖为单位旋转。该校正与机体安装 TF 分开维护。C 板 IMU 的驱动使用 `imu_link`。Orbbec 驱动发布 `camera_link` 下的光学和流坐标系。更改 Orbbec 的 `camera_name` 时，把 URDF 中相机的 link 名称及对应关节的 child 同步改为新名称加 `_link`。

标定后，直接修改对应型号宏或 C 板固定关节的 `<origin xyz="..." rpy="..."/>`。`xyz` 表示传感器原点在 `base_link` 中的位置，单位为米，正方向依次为车体前、左、上。`rpy` 依次表示绕固定 X、Y、Z 轴的滚转、俯仰和偏航角，单位为弧度。

```bash
COLCON_DEFAULTS_FILE="$PWD/docker/robot_core/colcon-defaults.yaml" colcon build --packages-up-to track_sensor_kit
source install/robot_core/setup.bash
ros2 launch track_sensor_kit track_sensor_kit.launch.py
# 单独调试另一种安装组合时，先停止现有 Sensor Kit，再执行
ros2 launch track_sensor_kit track_sensor_kit.launch.py lidar_model:=livox_mid360s camera_model:=orbbec_gemini_345lg
```

修改外参后重新构建并重启 Sensor Kit。整车切换型号须按部署流程更新容器环境、驱动及专口配置。新增型号时在硬件表登记，在对应 `joint` 之前按 `lidar_<型号>` 或 `camera_<型号>` 添加单个含有 `origin` 的宏，保持输出帧名不变。

## TODO

- [ ] 复核 URDF 尺寸，对照实车测量值检查各传感器相对 `base_link` 的安装位置。
