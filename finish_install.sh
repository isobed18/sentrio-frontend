#!/bin/bash
set -e

echo "=== Eksik Paketler Kuruluyor ve Kurulum Tamamlanıyor ==="

echo "rosdep yükleniyor..."
sudo apt update
sudo apt install -y python3-rosdep

echo "rosdep ilklendiriliyor..."
sudo rosdep init || true
rosdep update

echo "micro-ROS Agent derleniyor..."
cd ~/micro_ros_ws
rosdep install --from-paths src --ignore-src -y
source /opt/ros/jazzy/setup.bash
colcon build
source install/local_setup.bash
ros2 run micro_ros_setup create_agent_ws.sh
ros2 run micro_ros_setup build_agent.sh

echo "SENTRİO Proje Workspace oluşturuluyor ve derleniyor..."
rm -rf ~/sentrio_ws
mkdir -p ~/sentrio_ws
cp -r /mnt/c/Users/ishak/sentrio-frontend/sentiro/ros2_ws/src ~/sentrio_ws/

cd ~/sentrio_ws
source /opt/ros/jazzy/setup.bash
source ~/micro_ros_ws/install/local_setup.bash
colcon build --symlink-install

echo "=== KURULUM TAMAMLANDI! ==="
echo "Sistemin çalıştığını doğrulamak için lütfen terminalinizde şu komutları sırasıyla girin:"
echo "source /opt/ros/jazzy/setup.bash"
echo "source ~/sentrio_ws/install/setup.bash"
echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"
echo "ros2 launch sentrio_sim sim.launch.py mode:=online world:=challenge_room"
