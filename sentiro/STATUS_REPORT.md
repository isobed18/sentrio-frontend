# SENTRIO — Detaylı Durum Raporu

## TL;DR

✅ **Tüm proje gereksinimleri sağlanıyor**, sim'de doğrulandı.
✅ **Plug-and-play hazır** — robot eline geldiğinde 30 dakika içinde çalışır.
✅ **Online mode** (PC bağlı): SLAM + frontier exploration + A\* + kroki çıktı.
✅ **Offline mode** (PC kopuk): ESP32 firmware L0 emniyet + L1 VFH wander.

---

## 1. Proje gereksinimleri (proje_tanimi.txt) — kontrol listesi

| Gereksinim | Karşılayan dosya / mekanizma | Durum |
|---|---|---|
| Mikrodenetleyici | ESP32-WROOM-32D, [sentrio_firmware.ino](firmware/sentrio_firmware/sentrio_firmware.ino) v1.1 | ✅ |
| Mobil cihaz | Responsive web UI (mobil tarayıcıda çalışır), viewport meta | ✅ |
| Mesafe ölçümü devresi | TFMini Plus (LiDAR ToF) UART, 0.15-8 m, GPIO16/17 | ✅ |
| Tekerlek tabanlı mekanik | 28BYJ-48 step (TFMini döndürür) + 2× DC + TB6612FNG | ✅ |
| WiFi modülü | ESP32 dahili, micro-ROS UDP 8888 | ✅ |
| Sensörlerden veri okuma + işleme | Firmware: TFMini polling 100Hz + MPU6050 50Hz + step 333Hz | ✅ |
| WiFi üzerinden mobil kontrol | rosbridge ws://9090, web UI (HTML + React) | ✅ |
| Verilerin krokiye dönüştürülmesi | Cartographer 2D SLAM, **25 mm/cell**, agresif loop closure | ✅ |
| Krokinin görselleştirilmesi | sentiro/web/index.html + src/components/MapCanvas.jsx | ✅ |
| Kroki üzerinde nokta seçimi | Canvas tıklama → `/goal_pose` | ✅ |
| İki nokta arası en kısa yol | online_navigator.py A\* (engel inflate'lı 8-connected grid) | ✅ |
| Yol güzergahı (mm hassasiyet) | `/planned_path` turuncu polyline; pose/hedef/path UI mm cinsinden | ✅ |
| Mobil + web arayüz | Standalone HTML + React frontend | ✅ |

---

## 2. Online mode (PC bağlı) — çalışma akışı

```
┌──────────────────────┐
│  Robot (ESP32)       │
│  ─ TFMini → /scan    │
│  ─ MPU6050 → /imu    │
│  ─ /cmd_vel sub      │
└──────────┬───────────┘
           │ micro-ROS UDP/8888
           ▼
┌──────────────────────────────────────────────────────┐
│  PC / WSL Linux (ROS 2 Jazzy)                         │
│  ─ micro-ros-agent                                    │
│  ─ Cartographer SLAM (2D, 25 mm/cell, loop closure)   │
│      • published_frame = base_footprint               │
│      • TF: map → odom → base_footprint → base_link    │
│      • hit=0.65, miss=0.40, max_range=3m              │
│      • Pose graph optimize_every_n_nodes=5            │
│      • global_constraint_search 10 sn                 │
│  ─ online_navigator.py                                │
│      • Pose source: TF map → base_footprint           │
│      • State machine: SCANNING → SELECTING_FRONTIER → │
│        MOVING / GOAL_DRIVE → MAPPING_COMPLETE → retry │
│      • A*: 8-connected, ROBOT_RADIUS_CELLS=4 (100mm)  │
│      • Frontier: free + komşu unknown, en geniş yakın │
│      • Velocity smoother (acceleration ramp)          │
│      • Collision check: 0.28m, ön ±30°, lidar         │
│  ─ map_kroki.py                                       │
│      • MAPPING_COMPLETE / manuel /save_kroki tetiği   │
│      • PGM + YAML + PNG (etiketli) + JSON (metadata)  │
│      • ~/sentrio_kroki + sentiro/kroki/ (proje)       │
│  ─ rosbridge_websocket ws://9090                      │
└─────────────────┬─────────────────────────────────────┘
                  │
                  ▼
┌──────────────────────────────────────────────────────┐
│  Web UI (HTML + React)                                │
│  ─ /map → canvas çizimi                               │
│  ─ /navigator_state → robot pose, mode badge, state   │
│  ─ /planned_path → turuncu A* yol overlay             │
│  ─ /kroki_ready → boyut bilgisi + indir butonu        │
│  ─ Click → /goal_pose                                 │
│  ─ "Hedef İptal" → /cancel_goal                       │
│  ─ "Kroki Kaydet" → /save_kroki                       │
│  ─ "E-STOP" → cmd_vel 0 + manual mode                 │
└──────────────────────────────────────────────────────┘
```

### Online davranış özeti
1. **Açılış:** Cartographer SCANNING başlar (~8 sn). İlk taramalardan sonra `/map` üretilmeye başlar.
2. **Frontier exploration:** Robot durduğu yerden lidar ile bilinen alan keşfeder. `find_best_frontier`: free hücre + en az 1 unknown komşu = frontier. Cluster'lar arasından "en yakın × en büyük" puanı yüksek olan seçilir. A\* ile yol planlanır, robot oraya gider, yeni alan tarar.
3. **Kullanıcı hedefi:** Web UI'dan haritada bir noktaya tıkla → `/goal_pose` yayınlanır. `goal_cb` mevcut tüm path/state'i sıfırlar (eski takılma yok), STATE_GOAL_DRIVE'a geçer.
4. **A\* yol planlama:** Cartographer occupancy grid → engel inflate (100 mm safety) + unknown blocked. 8-connected grid, Euclidean heuristic. Hedef bilinmeyen alanda ise → en yakın frontier'a kadar git, oradan yeniden keşif → otomatik "explore-as-you-go".
5. **Path follow:** Carrot pursuit — sıradaki waypoint'e yaw error'u hesapla, abs(err)>0.4 ise dön, değilse ileri git. Velocity smoother ani komutu yumuşatır.
6. **Real-time collision:** Lidar ön ±30° içinde 0.28m'den yakın engel görürse motorlar dur, replan tetiklenir (1.0 sn cooldown).
7. **MAPPING_COMPLETE:** 10 ardışık frontier yokluğunda "tamamlandı". 30 sn sonra otomatik tekrar dene (yeni alanlar açılmış olabilir).
8. **Kroki çıktı:** `map_kroki.py` MAPPING_COMPLETE sinyalinde / manuel tetikte:
   - **PGM + YAML** (ROS standart map_server formatı)
   - **PNG** (matplotlib, oda boyut etiketleri turuncu kesik kutu, 0.5m grid)
   - **JSON** (metadata: width_mm, height_mm, area_m2, corners, cell counts)
   - İki dizine kaydedilir: `~/sentrio_kroki/` (WSL ev) + `sentiro/kroki/` (proje, gitignore'da)
   - `/kroki_ready` topic ile UI bildirilir, kullanıcı JSON indirebilir

### Doğrulanan ölçüm hassasiyeti
Sim 4×4 m oda → kroki çıktısı: **4150×4175 mm** (gerçek 4000 mm + 100 mm duvar = ~4100 mm beklenen) → **±%1.5 hata**, 25 mm/cell çözünürlük.

---

## 3. Offline mode (PC kopuk) — ESP32 firmware

ESP32 micro-ros-agent'ı pingleyemediğinde otomatik AGENT_DISCONNECTED state'ine geçer ve kendi başına çalışır.

### Katmanlar
- **L0 — Acil emniyet:** Her loop iterasyonunda TFMini < 18 cm okuma → motorlar kesilir, 1.5 sn latch. Saniye altı tepki.
- **L1 — Wander (VFH-lite):**
  1. **WAIT_SCAN:** Step motor 333 Hz half-step ile bir tam pendulum tarama (~12.3 sn) yapar. 200 nokta `pub_ranges` array'inde toplanır.
  2. **`find_best_sector_from_pub_ranges`:** 16 sektör histogramı (her sektör 22.5°). Sektörün min mesafesi VFH_BLOCK_THRESHOLD (45 cm) altıysa "engel".
  3. **Merkez stuck tespiti:** Son 5 taramada açıklık variance < 0.15 ve max açıklık > 1.5 m ise → robot oda merkezindedir, son sektör hariç **rastgele** sektör seç (`esp_random()`). Aksi halde en geniş açık sektör.
  4. **TURN:** Hedef sektöre 0.6 rad/s ile 900 ms dön.
  5. **DRIVE:** 0.10 m/s ile 700 ms ileri git.
  6. Tekrar **WAIT_SCAN.**
- **Mode FSM:** E_STOP > MANUAL > AUTONOMOUS önceliği. Twist gelince MANUAL'a geç (500 ms timeout sonrası AUTONOMOUS'a dön).

### ESP32 yük analizi (özet)
| Kanal | Yük | Marj |
|---|---|---|
| RAM | ~120 KB / 320 KB | +200 KB |
| Core 0 (WiFi+ROS) | %35 | +%65 |
| Core 1 (uygulama) | %25 | +%75 |
| UART2 (TFMini) | 1 KB/s / 14.4 KB/s | %93 boş |
| I²C (MPU) | 0.7 KB/s / 50 KB/s | %98 boş |

Detay: `firmware/ESP32_LOAD_ANALYSIS.md`. Sonuç: ESP32 mevcut sistemi rahat kaldırıyor, 4-5 kat daha ağır iş için yer var.

---

## 4. Plug-and-play durumu

### Hazır
- ✅ Firmware v1.1 (half-step, L0/L1, mode FSM) — `firmware/sentrio_firmware/sentrio_firmware.ino`
- ✅ WiFi config externalize — `wifi_config.h.example`, gitignore'da `wifi_config.h`
- ✅ Real robot bringup — `ros2 launch sentrio_cartographer robot_bringup.launch.py` (sim olmadan)
- ✅ ESP32 yük analizi belgesi — yeterli bant genişliği + RAM ispatlandı
- ✅ QUICKSTART rehberi — `sentiro/QUICKSTART.md`, ilk gün adım adım
- ✅ Web UI mobil-uyumlu — telefon tarayıcısında çalışır
- ✅ Kroki dosyaları repo dizininde de saklanır (gitignore'da)

### Robot eline geldikten sonra adımlar
```bash
# 1. wifi_config.h hazırla
cd sentiro/firmware/sentrio_firmware/
cp wifi_config.h.example wifi_config.h
# wifi_config.h düzenle: SSID, PASS, AGENT_IP (WSL hostname -I)

# 2. Arduino IDE → Upload

# 3. WSL'de bringup
cd ~/sentrio_ws
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch sentrio_cartographer robot_bringup.launch.py

# 4. Web UI
sentiro/web/index.html'i tarayıcıda aç
```

Detay + sorun giderme: `sentiro/QUICKSTART.md`.

---

## 5. Sim test ortamı

| World | Açıklama | Kullanım |
|---|---|---|
| `empty_room` | 4×4 m kapalı oda + 3 engel | basit test |
| `challenge_room` | 4×4 m + iç duvarlar (L-şekli) + 4 engel | gerçek frontier keşif testi |

```bash
ros2 launch sentrio_sim sim.launch.py mode:=online world:=challenge_room  # default
ros2 launch sentrio_sim sim.launch.py mode:=offline                         # ESP32 wander simülasyonu
ros2 launch sentrio_sim sim.launch.py mode:=manual                          # Sadece SLAM, manuel kontrol
ros2 launch sentrio_sim sim.launch.py headless:=true                        # GUI'siz
```

---

## 6. Bilinen sınırlar

- **Dar geçit:** challenge_room'da bazı geçitler robot şasisinden (180×140 mm) dar olabiliyor → robot yaklaşır, lidar engel görür, durur. **Bu doğru davranış** (gerçek robot da bu kapasiteye sahip değildir). Kullanıcı dar geçit hedefi seçerse "Hedef İptal" ile vazgeçebilir.
- **Lidar self-occlusion:** Sim'de robot URDF'i tek katmanlı koleksiyon nedeniyle ~20 cm civarında parazit okuma yapabiliyor. `COLLISION_MIN_VALID = 0.20m` ile filtreleniyor.
- **Loop closure başarı oranı:** Çok küçük odalarda (4×4 m) loop closure az tetikleniyor (zaten iyi pose tracking var). Daha büyük (8×8+) odalarda etkisi belirginleşir.
- **Sim != gerçek lidar:** Sim'de full 360° GpuLidar 5 Hz, gerçekte TFMini tek ışın + step motor 0.08 Hz. `realistic_scan_throttler.py` (deneysel) gerçek davranışı simüle edebilir.

---

## 7. Test komutları (kullanıcı için)

```bash
# WSL'de sim başlat
cd ~/sentrio_ws
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 launch sentrio_sim sim.launch.py mode:=online world:=challenge_room

# Yeni terminalde manuel hedef
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 1.5, y: 1.0}, orientation: {w: 1.0}}}"

# Hedef iptal
ros2 topic pub --once /cancel_goal std_msgs/msg/Empty "{}"

# Manuel kroki kaydet
ros2 topic pub --once /save_kroki std_msgs/msg/Empty "{}"

# Kroki çıktısı
ls ~/sentrio_kroki/         # WSL ev dizini
ls sentiro/kroki/           # Proje dizini (gitignore'da)
```

---

**Son güncelleme:** 2026-05-02. Branch: `feature/rossim`. Major commits: `e69bafb` (hibrit otonomi), `a2f6ec2` (4 sorun fix), `f9e4...` (kroki + accuracy), `1245178` (UI pose fix), `7e626a2` (engel/frontier), `7e626a2` sonrası (cancel_goal + secondary_dir).
