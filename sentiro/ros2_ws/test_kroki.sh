#!/bin/bash
source /opt/ros/jazzy/setup.bash
source ~/sentrio_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

echo "=== Robot odayi dolasiyor (loop closure tetiklemek icin) ==="
# Birka? hedef vererek odayi gez
for goal in "0.0 1.5" "1.5 1.5" "1.5 -1.5" "-1.5 -1.5" "-1.5 1.5" "0.0 0.0"; do
  read x y <<< $goal
  echo "Hedef: ($x, $y)"
  ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
    "{header: {frame_id: map}, pose: {position: {x: $x, y: $y}, orientation: {w: 1.0}}}" 2>&1 | head -1
  sleep 12
done

echo
echo "=== Manuel kroki tetik (mapping_complete olmadan) ==="
ros2 topic pub --once /save_kroki std_msgs/msg/Empty "{}" 2>&1 | head -1

sleep 3

echo
echo "=== Kroki dosyalari ==="
ls -la ~/sentrio_kroki/ 2>&1 | tail -10

echo
echo "=== Son kroki json ==="
LATEST_JSON=$(ls -t ~/sentrio_kroki/*.json 2>/dev/null | head -1)
if [ -n "$LATEST_JSON" ]; then
  cat "$LATEST_JSON" | head -30
fi
