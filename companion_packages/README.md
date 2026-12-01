# companion_packages — Jetson 侧配套 ROS 2 包

配合本仓库的 `standard_robot_pp_ros2`（0x5A 帧族）使用。部署时把三个目录复制到工作空间 `src/`：

| 包 | 作用 |
|---|---|
| `sentry_robot_interfaces` | 遥测消息：`RobotImu` / `RobotStateInfo` / `RobotMotion` / `GimbalJointState`（对应 0x02/0x03/0x08/0x0C） |
| `sentry_robot_comm` | 备用 Python 桥（直接收发 0x5A 帧）+ `imu_frame_rotator`（把 Livox IMU 旋到 base 系，供 point_lio 使用） |
| `sentry_keyboard_teleop` | 键盘遥控 `keyboard_teleop`（WASD + QE，按住生效）与云台单轴 jog `gimbal_jog` |

## 构建与运行

```bash
cp -r companion_packages/sentry_robot_comm companion_packages/sentry_robot_interfaces \
      companion_packages/sentry_keyboard_teleop ~/ros_ws/src/
cd ~/ros_ws && colcon build --symlink-install

source /opt/ros/humble/setup.bash && source ~/ros_ws/install/setup.bash
ros2 run sentry_keyboard_teleop keyboard_teleop
ros2 run sentry_keyboard_teleop gimbal_jog --ros-args -p axis:=yaw -p delta:=0.15
```

## 注意

* `sentry_robot_comm` 与 `standard_robot_pp_ros2` **都会占用 `/dev/ttyACM0`**，不能同时运行。
* 键盘遥控要求遥控器（DBUS）失联，固件才会进入 `CHASSIS_JETSON` 模式。
* `gimbal_jog` 的 `frame` 参数需与固件匹配：编码器相对角固件用 `relative`（默认），旧 GYRO 固件用 `absolute`。
* 完整协议说明见 `sentry_ctrl` 仓库的 `PROTOCOL_ALIGNMENT.md`。
