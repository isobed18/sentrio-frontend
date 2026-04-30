# 🤖 SENTRİO — Otonom Haritalama Robotu

2WD araç şasisi üzerinde ESP32 + TFMini Plus LiDAR + MPU6050 IMU ile otonom haritalama ve navigasyon sistemi.

## Mimari

```
ESP32 (firmware)          ←── WiFi/UDP ──→   WSL Linux (ROS2 Humble)
├─ TFMini Plus (LiDAR)    /scan              ├─ micro-ros-agent
├─ MPU6050 (IMU)          /imu/data_raw      ├─ Cartographer → /map
├─ 28BYJ-48 (Step Motor)  /scan_control ←    ├─ Navigator → /cmd_vel
├─ TB6612FNG (DC Motor)   /cmd_vel ←         └─ Rosbridge → Web UI
└─ LED (GPIO2)
```

## Hızlı Başlangıç

### 1. ESP32 Firmware Yükleme
```bash
# Arduino IDE'de aç: firmware/sentrio_firmware.ino
# Board: ESP32-WROOM-32D
# WiFi ve IP bilgilerini güncelle (satır 53-56)
# Upload
```

### 2. ROS2 Workspace Kurulumu (WSL)
```bash
# Workspace'i kopyala
cp -r ros2_ws ~/sentrio_ws

# Build
cd ~/sentrio_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select sentrio_cartographer
source install/local_setup.bash
```

### 3. Başlatma
```bash
# Terminal 1: Tüm sistemi başlat
ros2 launch sentrio_cartographer mapping.launch.py

# Terminal 2: Navigator
ros2 run sentrio_cartographer navigator.py

# Terminal 3 (opsiyonel): Haritayı görüntüle
rviz2
```

### 4. Web Dashboard
`web/index.html` dosyasını tarayıcıda aç.

## Debug Adımları

### Step Motor Testi
Serial monitörde `[SCAN] İlk tarama başladı.` mesajı görülmeli.
ULN2003 üzerindeki 4 LED sırayla yanmalı.

### TFMini Testi
```bash
ros2 topic echo /scan --field ranges | head -20
```
Değerler 0.15-8.0 arasında olmalı.

### IMU Testi
```bash
ros2 topic echo /imu/data_raw --field linear_acceleration
```
Sabit durumda: `z ≈ 9.81`, `x ≈ 0`, `y ≈ 0`

### Cartographer Testi
```bash
ros2 topic echo /map --field info
```
`width` ve `height` > 0 olmalı.

## Donanım Bağlantıları

Detaylı pin şeması için `implementation_plan.md` dosyasına bakın.
