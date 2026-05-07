#!/bin/bash
# ─────────────────────────────────────────────────────────────────────
# SENTRIO V2 — Tek komutla tum sistemi baslat
#
# Kullanim:
#   bash start.sh              Normal calistirma
#   bash start.sh --rebuild    Oncelikle yeniden build et
#
# Bu script:
#   1. ROS2 + workspace ortamini source eder
#   2. CycloneDDS WSL config'ini ayarlar
#   3. Gerekirse rebuild yapar
#   4. ros2 launch calistirir
# ─────────────────────────────────────────────────────────────────────
set -e

WS="$HOME/sentrio_ws"
PROJECT_DIR="/mnt/c/Users/ishak/sentrio-frontend/sentiro/v2"
PKG_TARGET="$PROJECT_DIR/ros2_ws/src/sentrio_v2"

echo ""
echo "╔══════════════════════════════════════════════════════════╗"
echo "║            SENTRIO V2 — Sistem Baslatiliyor             ║"
echo "╚══════════════════════════════════════════════════════════╝"
echo ""

# ── 0. Eski process'leri temizle (DDS state taze olsun) ──────────
echo "==> Eski process'leri temizliyorum..."
pkill -f "ros2 launch sentrio" 2>/dev/null || true
pkill -f "ros2 launch rosbridge" 2>/dev/null || true
pkill -f "cartographer_node" 2>/dev/null || true
pkill -f "cartographer_occupancy_grid_node" 2>/dev/null || true
pkill -f "micro_ros_agent" 2>/dev/null || true
pkill -f "rosbridge_websocket" 2>/dev/null || true
pkill -f "static_transform_publisher" 2>/dev/null || true
pkill -f "pose_publisher.py" 2>/dev/null || true
pkill -f "navigator.py" 2>/dev/null || true
pkill -f "cmd_vel_mux.py" 2>/dev/null || true
pkill -f "kroki_saver.py" 2>/dev/null || true
sleep 1
echo "  ✓ Eski process'ler temizlendi"

# ── 1. ROS2 ortami ──────────────────────────────────────────────
if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  echo "✗ ROS2 Jazzy bulunamadi!"
  exit 1
fi
source /opt/ros/jazzy/setup.bash

# micro_ros_ws (micro_ros_agent burada)
if [ -f "$HOME/micro_ros_ws/install/setup.bash" ]; then
  source "$HOME/micro_ros_ws/install/setup.bash"
fi

# ── 2. Workspace kontrol ────────────────────────────────────────
if [ ! -d "$WS/install/sentrio_v2" ]; then
  echo "⚠ sentrio_v2 build edilmemis. Once install_wsl.sh calistir:"
  echo "  bash $PROJECT_DIR/setup/install_wsl.sh"
  exit 1
fi
source "$WS/install/setup.bash"

# ── 3. CycloneDDS (WSL icin SART) ───────────────────────────────
CFG_DIR=$(ros2 pkg prefix sentrio_v2)/share/sentrio_v2/config
CYCLONE_XML="$CFG_DIR/cyclonedds.xml"

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
if [ -f "$CYCLONE_XML" ]; then
  export CYCLONEDDS_URI="file://$CYCLONE_XML"
  echo "✓ CycloneDDS: $CYCLONE_XML"
else
  echo "⚠ cyclonedds.xml bulunamadi, DDS default ayarlarla calisacak"
fi

# Eski daemon'i durdur ki yeni env (RMW + CYCLONEDDS_URI) ile baslasin.
# Aksi halde 'ros2 topic list' eski daemon'a bagli kalir, topic'leri goremez.
ros2 daemon stop 2>/dev/null || true
sleep 0.5

# ── 4. Rebuild (opsiyonel) ───────────────────────────────────────
if [ "$1" = "--rebuild" ]; then
  echo ""
  echo "==> Rebuild yapiliyor..."
  cd "$WS"
  # Script izinleri (NTFS sorunu)
  chmod +x "$PKG_TARGET/scripts/"*.py 2>/dev/null || true
  colcon build --packages-select sentrio_v2 --symlink-install 2>&1 | tail -10
  chmod +x "$WS/install/sentrio_v2/lib/sentrio_v2/"*.py 2>/dev/null || true
  source "$WS/install/setup.bash"
  echo "  ✓ Rebuild tamam."
fi

# ── 5. Hizli kontrol ────────────────────────────────────────────
echo ""
echo "==> Hizli kontrol..."
MISSING=0
for pkg in cartographer_ros micro_ros_agent rosbridge_server; do
  if ! ros2 pkg list 2>/dev/null | grep -q "^${pkg}$"; then
    echo "  ✗ $pkg BULUNAMADI — sudo apt install ros-jazzy-$(echo $pkg | tr '_' '-')"
    MISSING=1
  fi
done
if [ $MISSING -eq 1 ]; then
  echo ""
  echo "⚠ Eksik paketler var. Devam etmeyi deneyelim..."
fi
echo "  ✓ Paketler hazir"

# ── 6. IP bilgisi ───────────────────────────────────────────────
echo ""
WSL_IP=$(hostname -I | awk '{print $1}')
echo "  WSL IP: $WSL_IP"
echo "  Web UI: sentiro/v2/web/index.html acin (ws://localhost:9090)"
echo "  ESP32 AGENT_IP bu olmali: $WSL_IP"

# ── 7. Launch ────────────────────────────────────────────────────
echo ""
echo "╔══════════════════════════════════════════════════════════╗"
echo "║  ros2 launch sentrio_v2 sentrio_v2.launch.py            ║"
echo "╚══════════════════════════════════════════════════════════╝"
echo ""

ros2 launch sentrio_v2 sentrio_v2.launch.py
