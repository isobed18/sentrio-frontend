#!/bin/bash
set -e

echo "=== SENTRİO ROS 2 Jazzy & Simülasyon Kurulumu Başlıyor ==="

# 1. ROS 2 Depolarını Ekle
echo "1. ROS 2 Repository anahtarları ekleniyor..."
sudo apt update && sudo apt install -y locales curl gnupg2 lsb-release build-essential git python3-pip
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# 2. ROS 2 Jazzy ve Paketlerin Kurulumu
echo "2. ROS 2 Jazzy, Gazebo Harmonic ve gereken eklentiler kuruluyor..."
sudo apt update
sudo apt install -y ros-jazzy-desktop
sudo apt install -y ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge ros-jazzy-ros-gz-interfaces
sudo apt install -y ros-jazzy-cartographer-ros ros-jazzy-rosbridge-server ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-nav-msgs ros-jazzy-sensor-msgs ros-jazzy-geometry-msgs ros-jazzy-std-msgs ros-jazzy-tf2-ros python3-colcon-common-extensions

# 3. Micro-ROS Kurulumu (Derleme ortamı hazırlanır)
echo "3. micro-ROS Agent hazırlanıyor..."
mkdir -p ~/micro_ros_ws/src
cd ~/micro_ros_ws
if [ ! -d "src/micro_ros_setup" ]; then
    git clone -b jazzy https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
fi
sudo apt update && rosdep init || true
rosdep update
rosdep install --from-paths src --ignore-src -y
source /opt/ros/jazzy/setup.bash
colcon build
source install/local_setup.bash
ros2 run micro_ros_setup create_agent_ws.sh
ros2 run micro_ros_setup build_agent.sh

# 4. Proje Workspace Hazırlığı
echo "4. SENTRİO Proje Workspace oluşturuluyor ve derleniyor..."
# Windows dizininden symlink oluşturarak güncel değişikliklerin yansımasını sağla
rm -rf ~/sentrio_ws
mkdir -p ~/sentrio_ws
ln -s /mnt/c/Users/ishak/sentrio-frontend/sentiro/ros2_ws/src ~/sentrio_ws/src

cd ~/sentrio_ws
source /opt/ros/jazzy/setup.bash
source ~/micro_ros_ws/install/local_setup.bash
colcon build --symlink-install

echo "=== KURULUM TAMAMLANDI! ==="
echo "Kullanmak için terminalinize şu komutları her seferinde girmelisiniz:"
echo "source /opt/ros/jazzy/setup.bash"
echo "source ~/micro_ros_ws/install/setup.bash"
echo "source ~/sentrio_ws/install/setup.bash"
echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"
