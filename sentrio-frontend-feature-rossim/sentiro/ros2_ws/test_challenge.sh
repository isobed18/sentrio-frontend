#!/bin/bash
# Challenge room kapsamli kesif testi — robot kose'den baslar, ic duvarin
# etrafindan dolanir, butun oda haritalanir.
source /opt/ros/jazzy/setup.bash
source ~/sentrio_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

echo "=== Robot baslangic (kose -1.5, -1.5) ==="
timeout 2 ros2 topic echo /odom --field pose.pose.position --once 2>&1 | head -3

echo
echo "=== Frontier kesif 30s ==="
sleep 30
timeout 2 ros2 topic echo /navigator_state --once 2>&1 | head -3
timeout 2 ros2 topic echo /odom --field pose.pose.position --once 2>&1 | head -3

echo
echo "=== Hedef 1: kuzey-bati (ic duvar B'nin uzerindeki acik alan) ==="
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: -1.5, y: 1.5}, orientation: {w: 1.0}}}" 2>&1 | head -1
sleep 25
timeout 2 ros2 topic echo /odom --field pose.pose.position --once 2>&1 | head -3

echo
echo "=== Hedef 2: kuzey-dogu (ic duvar A'nin sagi - gizli alan) ==="
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 1.5, y: 1.5}, orientation: {w: 1.0}}}" 2>&1 | head -1
sleep 30
timeout 2 ros2 topic echo /odom --field pose.pose.position --once 2>&1 | head -3

echo
echo "=== Hedef 3: guney-dogu (ic duvar B'nin sagindaki bolge) ==="
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 1.5, y: -1.5}, orientation: {w: 1.0}}}" 2>&1 | head -1
sleep 30
timeout 2 ros2 topic echo /odom --field pose.pose.position --once 2>&1 | head -3

echo
echo "=== Manuel kroki kaydet (final) ==="
ros2 topic pub --once /save_kroki std_msgs/msg/Empty "{}" 2>&1 | head -1
sleep 4

echo
echo "=== Son durum ==="
timeout 2 ros2 topic echo /map --field info --once 2>&1 | head -7

echo
echo "=== Kroki dosyalari ==="
ls -lt ~/sentrio_kroki/ | head -8

echo
echo "=== Son JSON ==="
LATEST_JSON=$(ls -t ~/sentrio_kroki/*.json 2>/dev/null | head -1)
if [ -n "$LATEST_JSON" ]; then
  cat "$LATEST_JSON"
fi
