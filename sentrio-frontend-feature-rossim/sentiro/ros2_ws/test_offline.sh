#!/bin/bash
source /opt/ros/jazzy/setup.bash
source ~/sentrio_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

echo "=== Robot baslangic ==="
timeout 2 ros2 topic echo /odom --field pose.pose.position --once 2>&1 | head -4

echo
echo "=== /robot_mode (offline_wander yayini) ==="
timeout 3 ros2 topic echo /robot_mode --once 2>&1 | head -3

echo
echo "=== /wander_state (anlik) ==="
timeout 3 ros2 topic echo /wander_state --once 2>&1 | head -5

echo
echo "=== 8 saniye bekle (en az 1 SCAN+TURN+DRIVE turu) ==="
sleep 8

echo "=== Robot pozu sonrasi 8s ==="
timeout 2 ros2 topic echo /odom --field pose.pose.position --once 2>&1 | head -4

echo "=== /wander_state sonrasi 8s ==="
timeout 3 ros2 topic echo /wander_state --once 2>&1 | head -5

echo
echo "=== 8 saniye daha bekle ==="
sleep 8

echo "=== Robot pozu sonrasi 16s ==="
timeout 2 ros2 topic echo /odom --field pose.pose.position --once 2>&1 | head -4

echo "=== Map bilgisi (cartographer hala calisiyor mu?) ==="
timeout 3 ros2 topic echo /map --field info --once 2>&1 | head -7
