# sentrio_sim

Sentrio robotunun **Gazebo Harmonic** simülasyonu (ROS 2 Jazzy).

Robotun ESP32 firmware'i tarafından üretilen / dinlenen tüm topic'ler birebir
aynı isimlerle simüle edilir. Yani gerçek robot olmadan tüm backend (Cartographer,
navigator, frontend) test edilebilir; gerçek robota geçince hiçbir değişiklik
gerekmez.

## Topic uyumluluğu

| Topic | Yön | Tip | Kaynak |
|---|---|---|---|
| `/scan` | sim → ROS | `sensor_msgs/LaserScan` | gz GpuLidar (200 örnek, 5 Hz) |
| `/imu/data_raw` | sim → ROS | `sensor_msgs/Imu` | gz Imu (50 Hz) |
| `/cmd_vel` | ROS → sim | `geometry_msgs/Twist` | DiffDrive plugin |
| `/odom` | sim → ROS | `nav_msgs/Odometry` | DiffDrive (ground-truth ek) |
| `/map` | Cartographer → ROS | `nav_msgs/OccupancyGrid` | SLAM çıktısı |
| `/scan_control` | ROS → ESP32 | `std_msgs/Bool` | Sim'de ignored (her zaman tarıyor) |
| `/robot_mode` | ESP32 → ROS | `std_msgs/String` | Sim'de yayınlanmıyor |

## Hızlı başlangıç (WSL Ubuntu 24.04 + ROS Jazzy)

```bash
# Tek seferlik kurulum (zaten yapılmış olmalı)
sudo apt install -y ros-jazzy-cartographer-ros ros-jazzy-rosbridge-suite \
  ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-ros-gz ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher

# Workspace
mkdir -p ~/sentrio_ws/src
cp -r /mnt/c/Users/ishak/sentro-frontend/sentiro/ros2_ws/src/* ~/sentrio_ws/src/
cd ~/sentrio_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install

# Simülasyonu başlat (GUI ile)
source install/setup.bash
ros2 launch sentrio_sim sim.launch.py

# Headless (sunucu sadece — daha hafif)
ros2 launch sentrio_sim sim.launch.py headless:=true

# Frontier exploration navigator'ı da çalıştır
ros2 launch sentrio_sim sim.launch.py navigator:=true
```

## Manuel kontrol denemesi

```bash
# Yeni terminal
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# Düz git
ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.15}, angular: {z: 0.0}}"

# Yerinde dön
ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.6}}"
```

## Web UI bağlantısı

`sentiro/web/index.html` dosyasını tarayıcıda aç — `ws://localhost:9090`'a
otomatik bağlanır, harita + IMU + manuel kontrol Web'den çalışır.

## Notlar

- **CycloneDDS zorunlu**: Jazzy'de cartographer ve rosbridge binary'lerinde
  fastcdr 2.2.5 ile ABI uyumsuzluğu var. Launch dosyası `RMW_IMPLEMENTATION`'ı
  otomatik set ediyor; manuel `ros2 topic` çağrılarında da export et.
- **TFMini "1-ışın"**: Gerçek robotta TFMini tek ışın + dönen step motor.
  Simülasyonda **direkt 360° GpuLidar** kullanıldı. Sebep: amaç sistem mantığını
  test etmek, donanımdaki step kayma sorununu değil. Step kayma ve VFH gibi
  algoritmalar gerçek robotta test edilecek.
- **Dünya**: 4×4 m kapalı oda, içinde bir kutu ve bir silindir engel.
  Daha karmaşık dünyalar `worlds/` altına eklenebilir.
