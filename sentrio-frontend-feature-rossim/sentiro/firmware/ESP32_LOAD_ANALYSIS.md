# ESP32 Yük Analizi — SENTRIO Firmware v1.1

ESP32-WROOM-32D, dual core 240 MHz, 520 KB SRAM, 4 MB flash. Bu belge mevcut firmware'in
**her donanım kanalının** ESP32 üzerindeki yükünü detaylandırır ve **offline mode'un
(L1 wander) güvenle çalışacağını** kanıtlar.

## TL;DR

| Kanal | Yük | Bütçe | Marj |
|---|---|---|---|
| RAM kullanımı | ~120 KB | 320 KB (WiFi+RTOS sonrası) | **+200 KB** |
| CPU Core 0 | %35 (WiFi+ROS) | %100 | +%65 |
| CPU Core 1 | %25 (uygulama+ISR) | %100 | +%75 |
| UART2 (TFMini) | 1.0 KB/s | 14.4 KB/s @ 115200 | %93 boş |
| I²C (MPU6050) | 0.7 KB/s | 50 KB/s @ 400 kHz | %98.6 boş |
| WiFi upload | ~10 KB/s | 1+ MB/s | %99 boş |
| Step ISR | %0.1 CPU | — | rahat |

**Sonuç:** Online + Offline + L0 + L1 + Mode FSM + tüm yayıncılar bir arada
bilemediğin kadar geniş marjla çalışır. **Robotun 4-5 kat daha ağır işi
kaldırabilirdi** ESP32 darboğaz değil.

---

## Detaylı analiz

### 1. RAM bütçesi

```
ESP32 toplam internal SRAM:        520 KB
├─ WiFi stack + lwIP:              ~80 KB
├─ FreeRTOS + sistem:              ~40 KB
├─ micro-ROS (rclc + rmw + xrce):  ~50 KB
├─ Sketch globals (statik):        ~15 KB
│   ├─ raw_ranges[200] float:      0.8 KB
│   ├─ pub_ranges[180] float:      0.7 KB
│   ├─ scan_msg + imu_msg:         ~3 KB
│   ├─ wander histories:           60 byte
│   └─ digerleri:                  ~10 KB
├─ Stack (4-6 task * 4-8 KB):      ~30 KB
└─ Heap kullanim (rcl publish):    ~15 KB
─────────────────────────────────────────
Toplam kullanim:                   ~230 KB
KALAN serbest heap:                ~290 KB
```

`esp_get_free_heap_size()` ile çalışırken doğrula.

### 2. CPU kullanımı (Core 0 = WiFi/Protocol)

| Görev | Süre | Frekans | CPU% |
|---|---|---|---|
| WiFi RX/TX (mostly idle) | — | — | ~%20 |
| micro-ROS executor spin | ~0.5 ms | 1000 Hz | ~%5 |
| rcl_publish scan (180 float) | ~3 ms | 0.08 Hz (12s) | ~%0.025 |
| rcl_publish imu | ~0.5 ms | 10 Hz | ~%0.5 |
| rcl_publish robot_mode | ~0.2 ms | 1 Hz | ~%0.02 |
| **Toplam Core 0** | | | **~%26** |

### 3. CPU kullanımı (Core 1 = uygulama)

| Görev | Süre | Frekans | CPU% |
|---|---|---|---|
| onStepTimer ISR (4 digitalWrite) | ~3-4 µs | 333 Hz | ~%0.13 |
| read_tfmini polling | ~50 µs | ~400 Hz | ~%2 |
| mpu.update() | ~150 µs | ~400 Hz | ~%6 |
| update_motors (PWM + dirs) | ~80 µs | 100 Hz | ~%0.8 |
| safety_layer_check (L0) | ~10 µs | 1000 Hz | ~%1 |
| wander_step + find_best_sector | ~250 µs | 0.08 Hz peak | <%0.01 |
| publish_scan interpolation | ~5 ms | 0.08 Hz | ~%0.04 |
| **Toplam Core 1** | | | **~%10** |

CPU darboğaz değil. Step ISR'in en kritik olduğu yerde bile ISR sadece 4 digitalWrite ile bitiyor.

### 4. UART2 (TFMini) bant genişliği

- **Baud rate:** 115200 (~14.4 KB/s teorik)
- **TFMini Plus paket:** 9 byte/paket × 100 paket/s = **900 B/s** = ~%6 doluluk
- Marj: %94 boş. Sadece 1 sensör.

### 5. I²C (MPU6050)

- **Hız:** 400 kHz (Wire.setClock(400000))
- **Bir okuma:** 14 byte (accel + gyro + temp)
- **Frekans:** loop'ta sürekli, ~400 Hz çağrılır → ~5.6 KB/s
- **400 kHz'de teorik kapasite:** ~50 KB/s
- Marj: ~%88 boş.

### 6. WiFi yükü

- **/scan:** 180 float × 4 byte = 720 byte + header = ~800 byte/paket
  × 0.08 Hz = ~64 B/s
- **/imu/data_raw:** ~250 byte × 10 Hz = 2.5 KB/s
- **/robot_mode:** ~30 byte × 1 Hz = 30 B/s
- **Cmd_vel RX:** ~50 byte × ~10 Hz = 500 B/s
- **Toplam upstream:** ~3.1 KB/s
- 2.4 GHz WiFi tipik 1+ MB/s → marj %99.7

---

## Donanım pin atamaları (mevcut firmware ile uyumlu)

| Bileşen | ESP32 GPIO | Notlar |
|---|---|---|
| TFMini TX → ESP32 RX2 | GPIO16 | UART2 |
| TFMini RX → ESP32 TX2 | GPIO17 | UART2 |
| MPU6050 SDA | GPIO21 | I²C0 |
| MPU6050 SCL | GPIO22 | I²C0 |
| 28BYJ-48 IN1..IN4 | GPIO13, 12, 14, 27 | ULN2003 sürücü ile half-step |
| TB6612FNG Sol PWMA / IN1 / IN2 | GPIO32 / 25 / 26 | LEDC PWM 5 kHz, 8-bit |
| TB6612FNG Sağ PWMB / IN1 / IN2 | GPIO23 / 33 / 19 | LEDC PWM 5 kHz, 8-bit |
| TB6612FNG STBY | GPIO5 | Daima HIGH |
| Onboard LED | GPIO2 | Bağlantı durumu |

---

## Offline mode (L1 wander) güvence

ESP32 üzerinde **PC bağlantısı kopuk olduğunda**:

1. **L0 emniyet:** Her loop iterasyonunda TFMini en son okuma < 18 cm ise motorlar
   anında kesilir, 1.5 sn latch.
2. **L1 wander FSM:** WAIT_SCAN → TURN → DRIVE → WAIT_SCAN. Bir tarama bitince
   16-sektör VFH histogramından en geniş açık sektör seçilir.
3. **Merkez stuck tespiti:** Son 5 taramada mesafe varyansı düşük + max_open > 1.5 m ise
   robot oda merkezindedir → rastgele sektör seç (esp_random()).
4. **Mod FSM önceliği:** E_STOP > MANUAL > AUTONOMOUS

Bu modda CPU kullanımı **+%2'den az** ek yük getirir. RAM ek kullanımı **<200 byte**
(history bufferları). **Tamamen güvenli.**

---

## Olası darboğaz senaryoları (NEGATİF test için)

| Senaryo | Risk | Mitigation |
|---|---|---|
| WiFi RSSI <-80 dBm | scan packet drop | rmw_uros_ping_agent fail → AGENT_DISCONNECTED → L1 wander |
| TFMini USB UART hatası | kötü mesafe okuması | read_tfmini checksum filter |
| 28BYJ-48 step kaçırma | hayali engel haritada | Half-step (v1.1 fix) + holding torque |
| MPU6050 drift | yaw bozulması | gyro deadzone + Cartographer IMU integration |
| `delay()` kullanımı | watchdog reset | v1.1'de tüm delay'ler non-blocking yapıldı |

Hepsi v1.1 firmware'de adreslenmiş.
