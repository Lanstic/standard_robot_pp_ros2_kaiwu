#!/usr/bin/env bash
# 停止 start_nav.sh 启动的所有进程（导航栈 + 串口驱动 + 静态 TF）
#   用法: bash ~/stop_nav.sh
set +u

echo "[1/4] 先杀 ros2 launch（它带 respawn，只杀节点会被不断拉起）..."
pkill -9 -f "ros2 launch" 2>/dev/null
sleep 2

echo "[2/4] 杀工作空间节点（livox/point_lio/nav2 组件/terrain/scan...）..."
pkill -9 -f "$HOME/ros_ws/install" 2>/dev/null
sleep 1

echo "[3/4] 杀系统节点（nav2/slam_toolbox/rviz/joy...）与静态 TF..."
pkill -9 -f "/opt/ros/humble/lib" 2>/dev/null
pkill -9 -f "static_transform_publisher" 2>/dev/null
sleep 2

echo "[4/4] 清理 DDS 残留与 daemon..."
rm -rf /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
source /opt/ros/humble/setup.bash 2>/dev/null
ros2 daemon stop >/dev/null 2>&1

L=$(pgrep -cf "ros2 launch")
W=$(pgrep -cf "ros_ws/install")
O=$(pgrep -cf "/opt/ros/humble/lib")
P=$(fuser /dev/ttyACM0 2>/dev/null | wc -w)
echo "剩余: launch=$L  workspace=$W  system=$O  串口占用=$P"
if [ "${L:-0}${W:-0}${O:-0}" = "000" ]; then
  echo "已全部停止。"
else
  echo "仍有残留，可再执行一次，或手动查看:"
  pgrep -af "ros2 launch|ros_ws/install|opt/ros/humble/lib" | head -5
fi
