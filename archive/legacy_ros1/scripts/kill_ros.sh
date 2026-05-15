#!/usr/bin/env bash
# Bunuh semua proses ROS/Gazebo/RViz yg nyangkut, biar gak numpuk pas relaunch.
# Pakai: bash ~/catkin_ws/src/scripts/kill_ros.sh
set -u
PATTERN="gzserver|gzclient|gazebo|rviz|move_group|roslaunch|rosmaster|robot_state_publisher|controller_manager|spawner|vision_node.py|pick_and_place.py|joint_state_publisher"

echo "[kill_ros] proses ROS sebelum:"
ps -eo pid,etime,comm | grep -iE "gzserver|gzclient|rviz|move_group|roslaunch|rosmaster|robot_state|controller|spawner" | grep -v grep || echo "  (sudah bersih)"

pkill -INT -f "roslaunch" 2>/dev/null
sleep 3
pkill -9 -f "$PATTERN" 2>/dev/null
sleep 2

if ps -eo comm | grep -qiE "gzserver|gzclient|move_group|rviz|rosmaster|roslaunch"; then
    echo "[kill_ros] MASIH ADA sisa:"
    ps -eo pid,comm | grep -iE "gzserver|gzclient|rviz|move_group|roslaunch|rosmaster|robot_state|controller|spawner" | grep -v grep
    echo "[kill_ros] kill paksa sekali lagi..."
    pkill -9 -f "$PATTERN" 2>/dev/null
    sleep 2
fi

if ps -eo comm | grep -qiE "gzserver|gzclient|move_group|rviz|rosmaster|roslaunch"; then
    echo "[kill_ros] WARNING: masih ada proses nyangkut, cek manual: ps aux | grep -i gazebo"
    exit 1
else
    echo "[kill_ros] BERSIH TOTAL."
fi
