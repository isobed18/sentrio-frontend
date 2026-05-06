#!/bin/bash
# Hareketi izleyip robot'un gercekten yer degistirdigini dogrula
source /opt/ros/jazzy/setup.bash
source ~/sentrio_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

echo "=== Initial scan (8s) ==="
sleep 10
echo "Init pose:"
timeout 2 ros2 run tf2_ros tf2_echo map base_footprint -r 1 2>&1 | grep "Translation" | head -1

echo
echo "=== Hedef: kuzey (+y) ==="
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 0.0, y: 1.5}, orientation: {w: 1.0}}}" 2>&1 | head -1

for i in 1 2 3 4 5; do
  sleep 5
  echo
  echo "=== t=${i}*5s ==="
  echo "Pose:"
  timeout 2 ros2 run tf2_ros tf2_echo map base_footprint -r 1 2>&1 | grep "Translation" | head -1
  echo "State:"
  timeout 2 ros2 topic echo /navigator_state --once 2>&1 | grep -E "state|robot_x|robot_y" | head -3
  echo "cmd_vel ornek:"
  timeout 1 ros2 topic echo /cmd_vel --once 2>&1 | head -8
done

echo
echo "=== Manuel kroki ==="
ros2 topic pub --once /save_kroki std_msgs/msg/Empty "{}" 2>&1 | head -1
sleep 4
ls -lt ~/sentrio_kroki/ | head -5
echo
echo "=== Final JSON ==="
LATEST=$(ls -t ~/sentrio_kroki/*.json | head -1)
if [ -n "$LATEST" ]; then cat "$LATEST" | head -25; fi
