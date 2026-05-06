# Sentrio – Robot Komuta Merkezi

ESP32 tabanlı otonom insansız kara aracı (İKA) için gerçek zamanlı web kontrol paneli.

ROS 2 rosbridge üzerinden WebSocket ile haberleşir. SLAM haritası görselleştirme, manuel sürüş kontrolü ve sistem izleme özelliklerini tek bir arayüzde sunar. Masaüstü ve mobil tarayıcılarda çalışır.

---

## 📸 Ekran Görüntüleri

### Masaüstü

![Desktop](imgs/desktop.png)

### Mobil

<p align="center">
  <img src="imgs/mobile-1.jpeg" alt="Mobil - Harita ve Kontrol" width="300" />
  <img src="imgs/mobile-2-console-log.jpeg" alt="Mobil - Kontrol ve Konsol" width="300" />
</p>

---

## 🚀 Özellikler

- **SLAM Haritası** – `/map` topic'inden gelen `OccupancyGrid` verisini Canvas üzerinde gerçek zamanlı render eder
- **Sürüş Kontrolü** – D-Pad (W/A/S/D/X) ile `/cmd_vel` topic'ine `geometry_msgs/Twist` komutu gönderir
- **Bağlantı Yönetimi** – WebSocket durumu canlı gösterilir, koptuğunda 3 saniyede otomatik yeniden bağlanır
- **Sistem Konsolu** – Renk kodlu, zaman damgalı log paneli (açılır/kapanır)
- **Responsive Tasarım** – Masaüstü ve mobil tarayıcılarda tam uyumlu
- **Dokunmatik Destek** – Mobil cihazlarda touch event'leri ile kontrol

---

## 🛠️ Teknoloji

| Katman | Teknoloji |
|---|---|
| Framework | React 19 + Vite 6 |
| ROS İletişimi | [roslibjs](https://github.com/RobotWebTools/roslibjs) (CDN) |
| Stil | Vanilla CSS (Glassmorphism, CSS Variables) |
| Font | Inter + JetBrains Mono (Google Fonts) |

---

## 📦 Kurulum

```bash
# Bağımlılıkları kur
npm install

# Geliştirme sunucusunu başlat
npm run dev
```

Tarayıcıda `http://localhost:5173` adresine git.

> **Not:** Mobil cihazdan erişmek için aynı ağda olduğunuzdan emin olun ve terminalde gösterilen `Network` adresini kullanın (örn. `http://192.168.1.X:5173`).

---

## 🔌 Bağlantı Gereksinimleri

Bu frontend tek başına çalışır ancak gerçek robot verisi görmek için:

1. **ROS 2 Humble** çalışan bir bilgisayar
2. **rosbridge_suite** kurulu ve çalışır durumda:
   ```bash
   ros2 launch rosbridge_server rosbridge_websocket_launch.xml
   ```
3. WebSocket varsayılan adresi: `ws://localhost:9090`

---

## 📁 Proje Yapısı

```
sentrio-frontend/
├── index.html              # Giriş noktası (CDN: roslibjs + eventemitter2)
├── package.json
├── vite.config.js
├── imgs/                   # Ekran görüntüleri
│   ├── desktop.png
│   ├── mobile-1.jpeg
│   └── mobile-2-console-log.jpeg
└── src/
    ├── main.jsx            # React kök
    ├── App.jsx             # Ana bileşen + ROS bağlantı yönetimi
    ├── App.css             # Layout
    ├── index.css           # Tasarım sistemi (renkler, animasyonlar)
    └── components/
        ├── Header.jsx/css          # Üst bar + durum göstergesi
        ├── ConnectionStatus.jsx/css # Bağlantı LED'i
        ├── MapCanvas.jsx/css       # SLAM harita canvas
        ├── ControlPad.jsx/css      # D-Pad motor kontrolü
        └── DebugConsole.jsx/css    # Sistem log konsolu
```

---

## 📡 ROS 2 Topic'leri

| Topic | Mesaj Tipi | Yön | Açıklama |
|---|---|---|---|
| `/map` | `nav_msgs/OccupancyGrid` | ROS → Web | Cartographer SLAM haritası |
| `/cmd_vel` | `geometry_msgs/Twist` | Web → ROS | Motor hareket komutu |
| `/scan` | `sensor_msgs/LaserScan` | ESP32 → ROS | TFMini LIDAR taraması |
| `/imu/data` | `sensor_msgs/Imu` | ESP32 → ROS | MPU6050 IMU verisi |

---

## 📄 Lisans

MIT
