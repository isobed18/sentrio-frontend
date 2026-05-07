#!/bin/bash
# ─────────────────────────────────────────────────────────────────────
# SENTRIO V2 — WSL kurulum: symlink + build + dependencies
# Plug-and-play: bu script bir kere calistir, sonra start.sh ile launch.
# ─────────────────────────────────────────────────────────────────────
set -e

PROJECT_DIR="/mnt/c/Users/ishak/sentrio-frontend/sentiro/v2"
WS="$HOME/sentrio_ws"
SRC="$WS/src"
PKG_LINK="$SRC/sentrio_v2"
PKG_TARGET="$PROJECT_DIR/ros2_ws/src/sentrio_v2"

echo "╔══════════════════════════════════════════════════════════╗"
echo "║            SENTRIO V2 — WSL Kurulum                     ║"
echo "╚══════════════════════════════════════════════════════════╝"

# ── 1. ROS2 ortami ──────────────────────────────────────────────
echo ""
echo "==> [1/7] ROS2 Jazzy ortami yukleniyor..."
if [ -f /opt/ros/jazzy/setup.bash ]; then
  source /opt/ros/jazzy/setup.bash
  echo "  ✓ ROS2 Jazzy bulundu"
else
  echo "  ✗ /opt/ros/jazzy/setup.bash bulunamadi! Oncelikle ROS2 Jazzy kur."
  exit 1
fi

# ── 2. Workspace olustur ────────────────────────────────────────
echo ""
echo "==> [2/7] Workspace: $WS"
mkdir -p "$SRC"

# ── 3. Symlink ──────────────────────────────────────────────────
echo ""
echo "==> [3/7] sentrio_v2 symlink: $PKG_LINK -> $PKG_TARGET"
if [ -e "$PKG_LINK" ] && [ ! -L "$PKG_LINK" ]; then
  echo "  ! Gercek klasor bulundu (symlink degil). Kaldiriliyor..."
  rm -rf "$PKG_LINK"
fi
if [ -L "$PKG_LINK" ]; then
  CUR_TARGET=$(readlink "$PKG_LINK")
  if [ "$CUR_TARGET" != "$PKG_TARGET" ]; then
    echo "  ! Eski symlink farkli hedefte ($CUR_TARGET). Yenileniyor..."
    rm "$PKG_LINK"
    ln -s "$PKG_TARGET" "$PKG_LINK"
  else
    echo "  ✓ Symlink zaten dogru."
  fi
else
  ln -s "$PKG_TARGET" "$PKG_LINK"
  echo "  ✓ Symlink olusturuldu."
fi

# ── 4. APT bagimliliklari ───────────────────────────────────────
echo ""
echo "==> [4/7] APT bagimliliklari yukleniyor..."
sudo apt-get update -qq
sudo apt-get install -y --no-install-recommends \
  ros-jazzy-cartographer-ros \
  ros-jazzy-rosbridge-server \
  ros-jazzy-tf-transformations \
  ros-jazzy-rmw-cyclonedds-cpp \
  ros-jazzy-micro-ros-agent \
  python3-numpy python3-matplotlib \
  2>&1 | tail -5 || echo "  ! apt install kismen basarisiz; mevcut paketlerle devam."
echo "  ✓ APT bagimliliklari tamam."

# ── 5. Script izinleri (NTFS uzerinde exec bit sorunlu) ────────
echo ""
echo "==> [5/7] Script dosyalarina calisma izni veriliyor..."
chmod +x "$PKG_TARGET/scripts/"*.py 2>/dev/null || true
# colcon'un install ettigi yerde de izin ver (build sonrasi)
echo "  ✓ chmod +x uygulandı."

# ── 6. colcon build ─────────────────────────────────────────────
echo ""
echo "==> [6/7] colcon build (sentrio_v2, symlink-install)..."
cd "$WS"
colcon build --packages-select sentrio_v2 --symlink-install 2>&1 | tail -20

# Build sonrasi install edilen script'lere de +x ver
if [ -d "$WS/install/sentrio_v2/lib/sentrio_v2" ]; then
  chmod +x "$WS/install/sentrio_v2/lib/sentrio_v2/"*.py 2>/dev/null || true
fi

# ── 7. Dogrulama ────────────────────────────────────────────────
echo ""
echo "==> [7/7] Dogrulama..."

if [ ! -d "$WS/install/sentrio_v2" ]; then
  echo "  ✗ Build BASARISIZ — install/sentrio_v2 yok!"
  exit 1
fi
echo "  ✓ install/sentrio_v2 mevcut"

source "$WS/install/setup.bash"

# Config dosyalari kontrolu
CFG_DIR=$(ros2 pkg prefix sentrio_v2 2>/dev/null)/share/sentrio_v2/config
if [ -f "$CFG_DIR/sentrio_v2.lua" ]; then
  echo "  ✓ sentrio_v2.lua config bulundu: $CFG_DIR/sentrio_v2.lua"
else
  echo "  ✗ sentrio_v2.lua config BULUNAMADI! ($CFG_DIR)"
  exit 1
fi

if [ -f "$CFG_DIR/cyclonedds.xml" ]; then
  echo "  ✓ cyclonedds.xml config bulundu"
else
  echo "  ⚠ cyclonedds.xml bulunamadi — WSL'de DDS sorunu olabilir"
fi

# Launch dosyasi kontrolu
LAUNCH_DIR=$(ros2 pkg prefix sentrio_v2 2>/dev/null)/share/sentrio_v2/launch
if [ -f "$LAUNCH_DIR/sentrio_v2.launch.py" ]; then
  echo "  ✓ Launch dosyasi bulundu"
else
  echo "  ✗ Launch dosyasi BULUNAMADI! ($LAUNCH_DIR)"
  exit 1
fi

# Kritik paketler
echo ""
echo "  Paket kontrolu:"
for pkg in cartographer_ros micro_ros_agent rosbridge_server tf2_ros; do
  if ros2 pkg list 2>/dev/null | grep -q "^${pkg}$"; then
    echo "    ✓ $pkg"
  else
    echo "    ✗ $pkg BULUNAMADI!"
  fi
done

# RMW kontrolu
if dpkg -l ros-jazzy-rmw-cyclonedds-cpp 2>/dev/null | grep -q '^ii'; then
  echo "    ✓ rmw_cyclonedds_cpp"
else
  echo "    ⚠ rmw_cyclonedds_cpp kurulu degil, FastRTPS kullanilacak"
fi

echo ""
echo "╔══════════════════════════════════════════════════════════╗"
echo "║  ✓ V2 kurulum tamamlandi!                               ║"
echo "╠══════════════════════════════════════════════════════════╣"
echo "║  Kullanim:                                               ║"
echo "║    cd $PROJECT_DIR                              ║"
echo "║    bash start.sh                                         ║"
echo "║                                                          ║"
echo "║  veya elle:                                              ║"
echo "║    source $WS/install/setup.bash                ║"
echo "║    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp          ║"
echo "║    export CYCLONEDDS_URI=file://\$CFG_DIR/cyclonedds.xml  ║"
echo "║    ros2 launch sentrio_v2 sentrio_v2.launch.py           ║"
echo "╚══════════════════════════════════════════════════════════╝"
