#!/usr/bin/env bash
# 一键启动 sentry 导航（SLAM 模式）
#   用法:  ./start_nav.sh            # 只起栈
#          ./start_nav.sh rviz       # 同时在 Jetson 桌面开 RViz
set +u

USE_RVIZ=false
[ "${1:-}" = "rviz" ] && USE_RVIZ=true

source /opt/ros/humble/setup.bash
source "$HOME/ros_ws/install/setup.bash"

echo "[1/5] 清理旧进程（必须彻底，否则多套栈并存会 CPU 打满、地图不涨）..."
# launch 进程必须单独杀：它带 respawn，只杀节点会被不断拉起
pkill -9 -f "ros2 launch" 2>/dev/null
sleep 2
pkill -9 -f "$HOME/ros_ws/install" 2>/dev/null
pkill -9 -f "/opt/ros/humble/lib" 2>/dev/null
pkill -9 -f "static_transform_publisher" 2>/dev/null
sleep 3
rm -rf /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null

LEFT=$(pgrep -cf "ros_ws/install")
if [ "${LEFT:-0}" -ne 0 ]; then
  echo "警告: 仍有 $LEFT 个工作空间进程未退出，请手动检查:"
  pgrep -af "ros_ws/install" | head -5
fi

echo "[2/5] 串口驱动（底盘控制；respawn 必须关闭，否则会累积多实例抢串口）..."
setsid nohup ros2 launch standard_robot_pp_ros2 standard_robot_pp_ros2.launch.py \
  use_gimbal_manager:=False use_respawn:=False > /tmp/nav_driver.log 2>&1 &
sleep 6

echo "[3/5] 静态 TF（base_footprint -> gimbal_yaw -> front_mid360）..."
setsid nohup ros2 run tf2_ros static_transform_publisher \
  --frame-id base_footprint --child-frame-id gimbal_yaw > /tmp/tf_gimbal.log 2>&1 &
setsid nohup ros2 run tf2_ros static_transform_publisher \
  --frame-id gimbal_yaw --child-frame-id front_mid360 > /tmp/tf_lidar.log 2>&1 &
sleep 2

echo "[4/5] 导航栈（livox 驱动 + point_lio + IMU 中继 + nav2）..."
setsid nohup ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
  slam:=True use_rviz:=$USE_RVIZ use_respawn:=False > /tmp/nav_stack.log 2>&1 &

echo "[5/5] 等待 45 s 后自检..."
sleep 45
DRV=$(pgrep -cf standard_robot_pp_ros2_node)
SCAN=$(pgrep -cf pointcloud_to_laserscan)
PORT=$(fuser /dev/ttyACM0 2>/dev/null | wc -w)
ACT=$(grep -c "Managed nodes are active" /tmp/nav_stack.log 2>/dev/null || echo 0)
cat <<EOF

自检结果（期望：driver=1 scan=1 port=1 active=2）
  driver=$DRV  scan=$SCAN  串口占用=$PORT  lifecycle_active=$ACT

RViz:
  ros2 run rviz2 rviz2 -d \\
    ~/ros_ws/install/pb2025_nav_bringup/share/pb2025_nav_bringup/rviz/nav2_default_view.rviz

使用提示：
  * 遥控器必须关闭，固件才会进入 CHASSIS_JETSON 模式；
  * RViz 里 Fixed Frame 设为 map，用 "2D Goal Pose" 点目标；
  * 目标必须在已建图区域内，否则报 Goal Coordinates were outside map bounds；
  * 速度上限 v_linear_max=0.5 m/s（原 2.5，备份 /tmp/nav2_params_speed_backup.yaml）；
  * 不要同时启动 sentry_robot_comm 的 serial_bridge（抢串口）。
EOF
