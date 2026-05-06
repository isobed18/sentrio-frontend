# SENTRIO Quickstart — Robot Eline Geldiginde 30 Dakikada Calisir

Bu dökuman robot fiziksel olarak elinize geldikten sonra **plug-and-play**
calistirma adimlarini icerir. Sim ortami zaten kurulmus durumda; bu rehber
sadece sim → gercek robot **gecisi**.

---

## 0. On kontrol (5 dk)

### 0.1 Donanim baglantilari (firmware ile bire bir uyumlu)

| Bileşen | ESP32 Pin |
|---|---|
| TFmini Plus TX (mavi) → ESP32 RX2 | GPIO16 |
| TFmini Plus RX (beyaz) → ESP32 TX2 | GPIO17 |
| TFmini VCC (5V) / GND | 5V / GND |
| MPU6050 SDA | GPIO21 |
| MPU6050 SCL | GPIO22 |
| MPU6050 VCC (3.3V) / GND | 3.3V / GND |
| 28BYJ-48 IN1..IN4 (ULN2003 driver) | GPIO13, 12, 14, 27 |
| TB6612FNG PWMA / AIN1 / AIN2 (sol motor) | GPIO32 / 25 / 26 |
| TB6612FNG PWMB / BIN1 / BIN2 (sag motor) | GPIO23 / 33 / 19 |
| TB6612FNG STBY (daima HIGH) | GPIO5 |

### 0.2 Donanim akim ihtiyaci

- ESP32: 250 mA tepe (WiFi)
- TFMini Plus: 200 mA
- MPU6050: <10 mA
- 28BYJ-48: 240 mA tipik
- 2× DC motor: 500-800 mA tepe
- **Toplam tepe ~2 A** → en az 5V/2.5A güç kaynağı

---

## 1. Firmware yukle (10 dk)

```bash
# 1. WiFi/Agent IP konfigure et
cd sentiro/firmware/sentrio_firmware/
cp wifi_config.h.example wifi_config.h
# wifi_config.h dosyasini ac, kendi WIFI_SSID / WIFI_PASS / AGENT_IP yaz
# AGENT_IP = WSL Linux'unun IP'si:
#   wsl -d Ubuntu -- bash -c 'hostname -I'

# 2. Arduino IDE'de:
#    - Board: ESP32 Dev Module
#    - Upload Speed: 921600
#    - Library: micro_ros_arduino (jazzy branch — README'de kurulum)
#    - Library: MPU6050_light
#    - Sketch > Upload
```

Serial Monitor (115200 baud) ile dogrulama:
```
[SENTRIO] Firmware v1.1 (half-step + autonomy) baslatiliyor...
[MPU6050] Kalibrasyon basliyor (1sn)...
[MPU6050] Kalibrasyon tamamlandi.
[SENTRIO] Setup tamamlandi. Agent bekleniyor...
```

LED durumlari:
- **Yavas yanip soner (500 ms):** Agent bekleniyor / kopuk
- **Hizli yanip soner (100 ms):** Agent bulundu, baglaniyor
- **Surekli yanik:** ROS bagli, sistem aktif

---

## 2. PC tarafini ayaga kaldir (5 dk)

WSL Ubuntu 24.04 + ROS Jazzy kurulumu zaten yapilmis durumda
(detay [README](README.md)). Robot ile cailşma:

```bash
# Terminal 1: micro-ros-agent + cartographer + navigator + rosbridge
cd ~/sentrio_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch sentrio_cartographer robot_bringup.launch.py

# Beklenen log:
#   [micro_ros_agent] [INFO] Listening at UDP4:8888
#   [micro_ros_agent] [INFO] create_participant ... session_id: 0x81
#   [cartographer_node] Subscribed: /scan, /imu/data_raw
#   [sentrio_online_navigator] hazir. /goal_pose ile hedef gonderebilirsiniz.
#   [sentrio_map_kroki] Cikti: /home/.../sentrio_kroki
```

Eger `[micro_ros_agent] session_id` mesaji gelmiyorsa **firmware ESP32'de
calismiyor veya WiFi/IP yanlis**:
- Serial Monitor'da firmware log'unu kontrol et
- WSL IP'sini guncelle (`hostname -I`) ve firmware'i yeniden yukle
- Modemde "client isolation" / "AP isolation" kapali olmali

---

## 3. Web UI'yi tarayicida ac (1 dk)

```
sentiro/web/index.html dosyasini cift tikla
```

Sag ust kose:
- **Yesil "Bagli" rozeti** = rosbridge OK
- **Mavi "ONLINE" rozeti** = ESP32 normal modda (PC bagli)
- **Sari "OFFLINE WANDER" rozeti** = ESP32 PC bagini kaybetti, kendi basina
  dolaniyor (bu normal calisma)

### UI ile yapabileceklerin:
1. **Harita gorme** — robot etrafi tararken canli updateleniyor
2. **Hedef gonderme** — haritada bir noktaya tikla, robot oraya A* ile gidecek
3. **Manuel kontrol** — "MANUEL" butonuna bas, WASD ile sur
4. **Acil durdur** — "E-STOP" butonu (kirmizi)
5. **Kroki kaydet** — sag panelde "Kroki Kaydet" — boyutlu PNG/PGM/JSON
   `~/sentrio_kroki/` altina kaydedilir

---

## 4. Sim → gercek robot fark ettiren noktalar

| Konu | Sim | Gercek robot |
|---|---|---|
| Lidar | gz GpuLidar 360°, 5 Hz | TFMini Plus tek isin + step motor, 0.08 Hz (12 sn/tur) |
| Konum | gz odom (ground truth) | Cartographer pose graph (loop closure ile) |
| Engel kacinma | gz collision | TFMini gercek mesafe + L0 emniyet |
| Offline mod | offline_wander.py (PC) | ESP32 firmware L1 wander |

Tek launch farkimiz var: gercek robotta `robot_bringup.launch.py` kullanilirken,
sim'de `sentrio_sim sim.launch.py mode:=...` kullanilir.

---

## 5. Test sirasi (ilk gun)

### Test 1: Sensor okumalari (2 dk)
```bash
# Yeni terminal
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# TFMini calisiyor mu?
ros2 topic hz /scan
# Beklenen: ~0.08 Hz (12 sn/tur)

# IMU?
ros2 topic hz /imu/data_raw
# Beklenen: ~10 Hz

# Bir tarama goster
ros2 topic echo /scan --field ranges --once | head -20
# 180 nokta, 0.15-8.0 m araliginda
```

### Test 2: Manuel surus (3 dk)
- UI'da "MANUEL" sec
- WASD: w=ileri, s=geri, a=sola don, d=saga don
- Robot duvarlardan kacindigini gor (L0 18 cm'de durur)

### Test 3: Otonom kesif (10 dk)
- UI'da "OTONOM" sec
- Robot etrafi tarar, frontier exploration
- Harita canli buyur, oda boyutu mm cinsinden gozukur
- Bekle: 1-2 frontier turu sonrasi MAPPING_COMPLETE
- "Kroki Kaydet" → boyutlu PNG indir

### Test 4: Iki nokta arasi gitme (5 dk)
- UI'da haritada bir noktaya tikla
- Turuncu yol cizilir (A* ile engellerden kacinarak)
- Robot oraya gider
- Hedefe ulaştiginda yesil isaretle gozukur, MAPPING_COMPLETE'e doner

### Test 5: Offline mod (5 dk)
- micro-ros-agent'i durdur (Ctrl+C)
- ESP32'de LED yavas yanip sonmeye baslar
- Robot kendi basina dolanmaya baslar (L1 wander)
- 16-sektor VFH ile en genis acik sektore yonelir
- Engel < 18 cm = anlik durdurma
- micro-ros-agent'i tekrar baslat → otomatik baglanir

---

## 6. Sorun giderme

### TFMini hicbir veri vermez
```
Serial Monitor: "[BEKLEME] LiDAR'dan hicbir veri gelmiyor"
```
- TFmini TX (mavi) GPIO16, RX (beyaz) GPIO17 — ters baglanmamis olmali
- 5V besleme, 3.3V degil
- `firmware/tfmini_test/tfmini_test.ino` ile test et

### Step motor kacirir, harita carpik
- v1.1 firmware'de **half-step + holding torque** var, eski versiyonu yuklediyseniz guncelleyin
- `STEP_DELAY_US 3000` (mevcut) yetersiz gorunuyorsa 4000'e cikartin
- Robot tarama esnasinda **kesin durmali** — DC motorlarin "kicking" yumusatmasi default

### Cartographer harita uretmiyor
```bash
ros2 topic hz /map           # Bos donerse problem
ros2 topic echo /tf | head   # base_link → laser_frame TF gorulmeli
```
- **frame mismatch:** Firmware `laser_frame` ve `imu_link` yayinliyor.
  robot_bringup.launch.py static TF bunlari `base_link`e baglar.

### micro-ros-agent baglanmiyor
- `wifi_config.h` icindeki AGENT_IP gercekten WSL IP'si mi?
  ```bash
  wsl -d Ubuntu -- bash -c 'hostname -I'
  # Cikan IP firmware'de olmali
  ```
- Modemde AP isolation kapali olmali
- ESP32 ile WSL ayni subnet'te olmali (192.168.x.x ayni)

### Robot saga/sola gidemiyor
- TB6612FNG STBY pinin HIGH oldugunu dogrula
- DC motor IN1/IN2 polarite — bir motor ters bagliysa robot daire cizer
  (firmware'de yazilim ile cevirebilir, MOT_L_IN1/IN2 swap)
- 5V/2A besleme yetiyor mu? Gerilim dustugunde motor calismaz

---

## 7. Yedek/geri donus stratejisi

Robot eline geldiginde ilk denemenin **basarisiz olmasi normal**. Plan:

1. **Adim 1 (Firmware Upload):** Calismazsa Serial Monitor log'u oku, sorun
   donanim mi yazilim mi belirle.
2. **Adim 2 (WiFi):** 5+ deneme yap, bazen modem bekleme yapar. wifi_config.h
   degisikliklerini sil, yeniden upload.
3. **Adim 3 (Cartographer):** Eger TF olmuyorsa robot_bringup.launch.py'deki
   static TF args'in dogru oldugunu kontrol et.

**Acil "robot calismiyor" durumunda:**
```bash
# Sim ortamina geri don, sistemin saglikli oldugunu dogrula
ros2 launch sentrio_sim sim.launch.py mode:=online world:=challenge_room
```
Sim calisiyorsa sorun fiziksel robot/firmware/WiFi tarafinda.

---

## 8. Demo gunu icin hazirlik

1. Bataryayi tam dolu tut (5V/2A guc kaynagi)
2. Robot acmadan once `wifi_config.h`'da SSID/PASS guncel mi kontrol et
3. WSL'de bringup launch'u onceden cailstir, bekleme modunda olsun
4. Web UI'yi tarayicida acik tut
5. Demo senaryosu: robot guvenli kose'den baslasin, otonom mod ile keşif yapsin,
   sonra kullanici haritada tiklayip robot yer degistirsin
6. **MAPPING_COMPLETE** gozukunce "Kroki Kaydet" → bilgisayarda PNG dosyasi
   gorulebilir

Iyi sanslar! 🤖
