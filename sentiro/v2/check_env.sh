#!/bin/bash
# SENTRIO V2 — Ortam kontrol scripti
source /opt/ros/jazzy/setup.bash 2>/dev/null
source $HOME/sentrio_ws/install/setup.bash 2>/dev/null

echo "=== SENTRIO V2 Ortam Kontrolu ==="
echo ""
echo "--- ROS2 paketleri ---"
for pkg in micro_ros_agent cartographer_ros rosbridge_server tf2_ros sentrio_v2; do
  if ros2 pkg list 2>/dev/null | grep -q "^${pkg}$"; then
    echo "  ✓ $pkg"
  else
    echo "  ✗ $pkg BULUNAMADI"
  fi
done

echo ""
echo "--- RMW ---"
echo "  RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-<ayarlanmamis>}"
if dpkg -l ros-jazzy-rmw-cyclonedds-cpp 2>/dev/null | grep -q '^ii'; then
  echo "  ✓ rmw_cyclonedds_cpp kurulu"
else
  echo "  ✗ rmw_cyclonedds_cpp kurulu degil"
fi

echo ""
echo "--- CycloneDDS config ---"
CFG_DIR=$(ros2 pkg prefix sentrio_v2 2>/dev/null)/share/sentrio_v2/config
if [ -f "$CFG_DIR/cyclonedds.xml" ]; then
  echo "  ✓ $CFG_DIR/cyclonedds.xml"
else
  echo "  ✗ cyclonedds.xml bulunamadi"
fi
if [ -f "$CFG_DIR/sentrio_v2.lua" ]; then
  echo "  ✓ $CFG_DIR/sentrio_v2.lua"
else
  echo "  ✗ sentrio_v2.lua bulunamadi"
fi

echo ""
echo "--- Python paketleri ---"
python3 -c 'import numpy; print("  ✓ numpy:", numpy.__version__)' 2>/dev/null || echo "  ✗ numpy"
python3 -c 'import matplotlib; print("  ✓ matplotlib:", matplotlib.__version__)' 2>/dev/null || echo "  ✗ matplotlib"

echo ""
echo "--- Ag bilgileri ---"
echo "  WSL IP: $(hostname -I | awk '{print $1}')"

echo ""
echo "--- ESP32 firmware hedefi ---"
grep -E 'AGENT_IP|WIFI_SSID' /mnt/c/Users/ishak/sentrio-frontend/sentiro/v2/firmware/sentrio_v2/wifi_config.h 2>/dev/null | head -3 || echo "  (wifi_config.h bulunamadi)"
echo ""
