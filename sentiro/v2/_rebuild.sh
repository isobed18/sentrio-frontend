#!/bin/bash
set -e
source /opt/ros/jazzy/setup.bash

cd ~/sentrio_ws

# Script izinleri
chmod +x /mnt/c/Users/ishak/sentrio-frontend/sentiro/v2/ros2_ws/src/sentrio_v2/scripts/*.py 2>/dev/null || true

# Build
echo "==> colcon build..."
colcon build --packages-select sentrio_v2 --symlink-install 2>&1
echo ""
echo "--- BUILD OK ---"

# Source
source install/setup.bash

# Verify
echo ""
echo "--- Config files ---"
CFG_DIR=$(ros2 pkg prefix sentrio_v2)/share/sentrio_v2/config
ls -la "$CFG_DIR/"

echo ""
echo "--- Launch files ---"
LAUNCH_DIR=$(ros2 pkg prefix sentrio_v2)/share/sentrio_v2/launch
ls -la "$LAUNCH_DIR/"

echo ""
echo "--- Installed scripts ---"
SCRIPTS_DIR=$(ros2 pkg prefix sentrio_v2)/lib/sentrio_v2
ls -la "$SCRIPTS_DIR/"

echo ""
echo "--- RMW check ---"
dpkg -l ros-jazzy-rmw-cyclonedds-cpp 2>/dev/null | grep -E '^ii|^rc' || echo "rmw_cyclonedds_cpp NOT INSTALLED"

echo ""
echo "--- micro_ros_agent check ---"
which micro_ros_agent 2>/dev/null || ros2 pkg list 2>/dev/null | grep micro_ros || echo "micro_ros_agent NOT FOUND"

echo ""
echo "=== DONE ==="
