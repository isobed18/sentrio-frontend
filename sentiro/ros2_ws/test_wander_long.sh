#!/bin/bash
source /opt/ros/jazzy/setup.bash
source ~/sentrio_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

echo "=== Robot baslangic ==="
timeout 2 ros2 topic echo /odom --field pose.pose.position --once 2>&1 | head -4

for i in 1 2 3 4 5 6; do
  sleep 8
  echo
  echo "=== Konum @ t=${i}*8s ==="
  timeout 2 ros2 topic echo /odom --field pose.pose.position --once 2>&1 | head -3
  echo "=== Wander state ==="
  timeout 2 ros2 topic echo /wander_state --once 2>&1 | head -2
done
