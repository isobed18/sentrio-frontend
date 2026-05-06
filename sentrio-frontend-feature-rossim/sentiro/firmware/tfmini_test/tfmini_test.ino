/*
 * SENTRİO - TFMini Plus LiDAR Ham Veri Test Kodu
 * SADECE LiDAR bağlantısını ve verisini doğrulamak içindir.
 * 
 * Bağlantılar:
 * TFMini TX (Mavi)   -> ESP32 GPIO16 (RX2)
 * TFMini RX (Beyaz)  -> ESP32 GPIO17 (TX2)
 * TFMini VCC (Kırmızı)-> ESP32 5V
 * TFMini GND (Siyah) -> ESP32 GND
 */

#include <Arduino.h>
#include <HardwareSerial.h>

#define TFMINI_RX 16
#define TFMINI_TX 17

HardwareSerial tfSerial(2);

// Ham veriyi (HEX) görmek isterseniz bunu 'true' yapın
bool print_raw_hex = false;

void setup() {
  Serial.begin(115200);
  // TFMini Plus default hızı 115200'dür.
  tfSerial.begin(115200, SERIAL_8N1, TFMINI_RX, TFMINI_TX);
  
  Serial.println("\n\n=========================================");
  Serial.println("TFMini Plus LiDAR Testi Basliyor...");
  Serial.println("=========================================\n");
  delay(100);
}

void loop() {
  if (tfSerial.available()) {
    
    // 1) HAM VERİ EKRANI (Sorun çözme amaçlı)
    if (print_raw_hex) {
      while (tfSerial.available()) {
        uint8_t b = tfSerial.read();
        if (b < 0x10) Serial.print("0");
        Serial.print(b, HEX);
        Serial.print(" ");
      }
      Serial.println();
      delay(50); // Ekrani yormamak icin
      return;
    }

    // 2) STANDART OKUMA VE AYRIŞTIRMA (0x59 0x59 formatı)
    if (tfSerial.available() >= 9) {
      if (tfSerial.read() == 0x59) {
        if (tfSerial.peek() == 0x59) {
          tfSerial.read(); // Ikinci 0x59'u oku
          
          uint8_t buf[7];
          tfSerial.readBytes(buf, 7);
          
          // Checksum hesapla
          uint8_t checksum = (0x59 + 0x59);
          for (int i = 0; i < 6; i++) {
            checksum += buf[i];
          }

          if (checksum == buf[6]) {
            uint16_t distance = buf[0] | (buf[1] << 8); // cm cinsinden
            uint16_t strength = buf[2] | (buf[3] << 8);
            uint16_t temp_raw = buf[4] | (buf[5] << 8);
            float temperature = (temp_raw / 8.0) - 256.0; // TFMini Sicaklik formulu

            Serial.print("[BASARILI] Mesafe: ");
            Serial.print(distance);
            Serial.print(" cm  |  Guc (Strength): ");
            Serial.print(strength);
            Serial.print("  |  Sicaklik: ");
            Serial.print(temperature);
            Serial.println(" C");
          } else {
            Serial.print("[HATA] Checksum yanlis! Beklenen: ");
            Serial.print(checksum, HEX);
            Serial.print(" Gelen: ");
            Serial.println(buf[6], HEX);
            
            // Bozuk paketi gosterelim:
            Serial.print("Bozuk Paket: 59 59 ");
            for(int i=0; i<7; i++) {
              Serial.print(buf[i], HEX); Serial.print(" ");
            }
            Serial.println();
          }
        } else {
          // Serial.println("[UYARI] Ikinci byte 0x59 degil.");
        }
      } else {
        // İlk byte 0x59 değilse atla
      }
    }
  } else {
    // Eger hic veri gelmiyorsa, en azindan yasadigini gostersin
    static unsigned long last_dot = 0;
    if (millis() - last_dot > 1000) {
      Serial.println("[BEKLEME] LiDAR'dan hicbir veri gelmiyor... Kablo temasini (Pin 16-17) kontrol edin.");
      last_dot = millis();
    }
  }
}
