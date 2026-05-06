#!/bin/bash
source /opt/ros/jazzy/setup.bash
source ~/sentrio_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

echo "=== Robot baslangic ==="
timeout 2 ros2 topic echo /odom --field pose.pose.position --once 2>&1 | head -4

echo
echo "=== Hedef gonder (1.5, 1.0) ==="
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 1.5, y: 1.0}, orientation: {w: 1.0}}}" 2>&1 | head -2

sleep 8

echo
echo "=== State sonrasi 8s ==="
timeout 2 ros2 topic echo /navigator_state --once 2>&1 | head -3

echo
echo "=== Robot pozu sonrasi 8s ==="
timeout 2 ros2 topic echo /odom --field pose.pose.position --once 2>&1 | head -4

echo
echo "=== Path noktalari sayisi ==="
timeout 3 ros2 topic echo /planned_path --once 2>&1 | grep -c frame_id

echo
echo "=== 8s daha bekle ==="
sleep 8
echo "=== Robot pozu sonrasi 16s ==="
timeout 2 ros2 topic echo /odom --field pose.pose.position --once 2>&1 | head -4
echo "=== State ==="
timeout 2 ros2 topic echo /navigator_state --once 2>&1 | head -3
