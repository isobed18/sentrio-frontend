#!/bin/bash
source /opt/ros/jazzy/setup.bash
source ~/sentrio_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

echo "=== Robot baslangic ==="
timeout 2 ros2 topic echo /odom --field pose.pose.position --once 2>&1 | head -4

echo
echo "=== Hedef (1.6, 0.0) - kutu engelin (0.8, 0.5) saginda ==="
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 1.6, y: 0.0}, orientation: {w: 1.0}}}" 2>&1 | head -2

echo
echo "=== Path planlanmasi icin bekle ==="
sleep 3
echo "=== Path noktalari (count) ==="
timeout 3 ros2 topic echo /planned_path --once 2>&1 | grep -c "frame_id"

echo
echo "=== 12 saniye hareket bekle ==="
sleep 12
echo "=== Robot pozu sonrasi 15s ==="
timeout 2 ros2 topic echo /odom --field pose.pose.position --once 2>&1 | head -4
echo "=== State ==="
timeout 2 ros2 topic echo /navigator_state --once 2>&1 | head -3
