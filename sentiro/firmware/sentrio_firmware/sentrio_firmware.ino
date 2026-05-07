/*
 * SENTRİO - Otonom Haritalama Robotu ESP32 Firmware (v1.1 - Half-Step + Hibrit
 * Otonom) Donanım: ESP32-WROOM-32D + TFMini Plus + MPU6050 + 28BYJ-48 +
 * TB6612FNG İletişim: micro-ROS over WiFi/UDP
 *
 * v1.1 değişiklikleri (step kaçırma fix + offline otonomluk):
 *   - Wave Drive (4 faz) yerine HALF-STEP (8 faz). Tutma momenti ~%50 yüksek.
 *   - STEPS_PER_REV 2048 -> 4096 (half-step çözünürlük 2x).
 *   - STEP_DELAY_US 4000 -> 3000 (333 Hz half-step ~ 167 Hz full-step
 * eşdeğeri).
 *   - Tarama arası delay(1500) yerine non-blocking pause (mpu.update sürekli
 * akar).
 *   - Tarama duruşunda son faz HIGH bırakılarak holding torque uygulanır.
 *   - L0 (acil durdurma): TFMini < SAFETY_HALT_M ise motor kesilir.
 *   - L1 (offline wander): agent kopukken VFH-lite ile çarpmadan dolaşır.
 *   - Mode FSM: E_STOP > MANUAL > AUTONOMOUS, /robot_mode topic'i ile yayın.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <sensor_msgs/msg/laser_scan.h>
#include <sensor_msgs/msg/imu.h>
#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/string.h>
#include <HardwareSerial.h>
#include <Wire.h>
#include <MPU6050_light.h>
#include <rmw_microros/rmw_microros.h>


// ═══════════════════════════════════════════════════════════════════════════════
// PIN TANIMLARI
// ═══════════════════════════════════════════════════════════════════════════════
#define TFMINI_RX 16
#define TFMINI_TX 17
#define STEP_IN1 13
#define STEP_IN2 12
#define STEP_IN3 14
#define STEP_IN4 27
#define MOT_L_PWM 32
#define MOT_L_IN1 25
#define MOT_L_IN2 26
#define MOT_R_PWM 23
#define MOT_R_IN1 33
#define MOT_R_IN2 19
#define MOT_STBY 5
#define ONBOARD_LED 2

// ═══════════════════════════════════════════════════════════════════════════════
// SABİTLER
// ═══════════════════════════════════════════════════════════════════════════════
// WiFi/Agent ayarlari ayri dosyada (wifi_config.h, .gitignore'da).
// Yoksa wifi_config.h.example'i kopyala, kendi degerlerinle doldur.
#define WIFI_SSID "İshak iPhone'u"
#define WIFI_PASS "ishak123"
#define AGENT_IP "172.20.10.5"
#define AGENT_PORT 8888

// 28BYJ-48 gercek disli orani 1/63.68395 (1/64 degil). Half-step modunda:
// 32 (rotor full step) * 2 (half) * 63.68 = 4076 half-step / tam tur.
// 4096 kullanmak her turda ~3.8° fazla rotasyona yol acar -> kablo sarilir.
#define STEPS_PER_REV 4076
#define NUM_SCAN_POINTS 200
#define PUBLISHED_RESOLUTION 180
#define INTERPOLATION_THRESHOLD 0.5f
#define STEP_DELAY_US 3000ULL
#define INTER_SCAN_PAUSE_MS 1500
#define GRAVITY_CONSTANT 9.806f
#define IDLE_TIMEOUT_MS 1500
#define GYRO_DEADZONE 0.03f
#define WHEEL_BASE 0.16f

// L0 acil emniyet: bu mesafenin altında (saniye altı tepki) motorlar kesilir.
#define SAFETY_HALT_M 0.18f
// L1 wander parametreleri
#define WANDER_DRIVE_MS 700       // her tarama sonrası ileri itme süresi
#define WANDER_TURN_MS 900        // hedef sektöre dönüş süresi
#define WANDER_LINEAR_SPEED 0.30f // motor stalling olmasin diye yuksek
#define WANDER_TURN_SPEED 1.2f    // donus hizi - PWM yeterince yuksek olsun
#define VFH_NUM_SECTORS 16
#define VFH_BLOCK_THRESHOLD_M 0.45f // bu uzaklığın altı engel sayılır
#define WANDER_HISTORY_LEN 5        // son N secim takibi
#define WANDER_OPEN_VARIANCE 0.15f  // bu altinda variance -> robot acik alanda
#define WANDER_OPEN_MIN_M                                                      \
  1.5f // acik alanda max acikLik bu uzerindeyse rastgele sec

// ═══════════════════════════════════════════════════════════════════════════════
// GLOBAL NESNELER
// ═══════════════════════════════════════════════════════════════════════════════
HardwareSerial tfSerial(2);
MPU6050 mpu(Wire);

rcl_publisher_t scan_pub, imu_pub, mode_pub;
rcl_subscription_t twist_sub, scan_ctrl_sub;
sensor_msgs__msg__LaserScan scan_msg;
sensor_msgs__msg__Imu imu_msg;
geometry_msgs__msg__Twist twist_msg;
std_msgs__msg__Bool scan_ctrl_msg;
std_msgs__msg__String mode_msg;
char mode_msg_buf[16];
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;

enum RosState {
  WAITING_AGENT,
  AGENT_AVAILABLE,
  AGENT_CONNECTED,
  AGENT_DISCONNECTED
};
RosState ros_state = WAITING_AGENT;
unsigned long last_led_time = 0;
bool led_state = false;
unsigned long connect_time = 0;

// Operasyonel mod (öncelik: E_STOP > MANUAL > AUTONOMOUS)
enum OpMode { OP_E_STOP, OP_MANUAL, OP_AUTONOMOUS };
volatile OpMode op_mode = OP_AUTONOMOUS;

float raw_ranges[NUM_SCAN_POINTS];
float pub_ranges[PUBLISHED_RESOLUTION];
volatile bool is_scanning = false;
volatile bool scanning_active = false;
int current_step = 0;
int step_dir = 1;
int64_t scan_start_nanos = 0;
unsigned long pause_started_at = 0;
bool inter_scan_pause = false;

float target_linear = 0.0f;
float target_angular = 0.0f;
unsigned long last_cmd_time = 0;

// L1 wander durumu (offline otonomi)
enum WanderPhase { WP_IDLE, WP_WAIT_SCAN, WP_TURN, WP_DRIVE };
WanderPhase wander_phase = WP_IDLE;
unsigned long wander_phase_started = 0;
float wander_target_speed_l = 0.0f;
float wander_target_speed_r = 0.0f;
// "Merkezde takilma" tespiti — son N taramada secilen sektor + max acikLik
int wander_recent_sectors[WANDER_HISTORY_LEN];
float wander_recent_open[WANDER_HISTORY_LEN];
int wander_recent_count = 0;
int wander_recent_idx = 0;

// L0 acil durdurma latch'i (iki taraf da set edebilir)
volatile bool emergency_latch = false;
unsigned long emergency_latched_at = 0;

// En son okunan geçerli mesafe (TFMini)
float global_last_range = 0.0f;

// ═══════════════════════════════════════════════════════════════════════════════
// STEP MOTOR - Half-Step (8 Faz) Wiring: IN1=A, IN2=B, IN3=C, IN4=D
// 8 faz örüntüsü:  A | AB | B | BC | C | CD | D | DA
// ═══════════════════════════════════════════════════════════════════════════════
const int stepPins[4] = {STEP_IN1, STEP_IN2, STEP_IN3, STEP_IN4};
const uint8_t halfstep_seq[8][4] = {
    {1, 0, 0, 0}, // 0  A
    {1, 1, 0, 0}, // 1  AB
    {0, 1, 0, 0}, // 2  B
    {0, 1, 1, 0}, // 3  BC
    {0, 0, 1, 0}, // 4  C
    {0, 0, 1, 1}, // 5  CD
    {0, 0, 0, 1}, // 6  D
    {1, 0, 0, 1}, // 7  DA
};
volatile int stepPhase = 0;

void apply_phase(int phase) {
  for (int i = 0; i < 4; i++) {
    digitalWrite(stepPins[i], halfstep_seq[phase][i] ? HIGH : LOW);
  }
}

// Tarama duraklarken son fazı korumak (holding torque) için stop_motor değil
// "park" çağırıyoruz; tüm coils'ı LOW etmek yerine son fazı bırakırız.
void hold_motor_position() {
  apply_phase(stepPhase); // last known phase enerjili kal
}

void release_motor() {
  for (int i = 0; i < 4; i++)
    digitalWrite(stepPins[i], LOW);
}

// ═══════════════════════════════════════════════════════════════════════════════
// HARDWARE TIMER ISR
// ═══════════════════════════════════════════════════════════════════════════════
hw_timer_t *step_timer = NULL;
portMUX_TYPE step_mux = portMUX_INITIALIZER_UNLOCKED;
volatile int isr_step_count = 0;
volatile int isr_step_dir = 1;

void IRAM_ATTR onStepTimer() {
  if (!is_scanning)
    return;

  stepPhase += isr_step_dir;
  if (stepPhase > 7)
    stepPhase = 0;
  if (stepPhase < 0)
    stepPhase = 7;

  // 4 dijital yazma; ISR içinde güvenli
  for (int i = 0; i < 4; i++) {
    digitalWrite(stepPins[i], halfstep_seq[stepPhase][i] ? HIGH : LOW);
  }

  portENTER_CRITICAL_ISR(&step_mux);
  isr_step_count++;
  portEXIT_CRITICAL_ISR(&step_mux);
}

void stepper_timer_start() {
  if (!step_timer) {
    step_timer = timerBegin(1000000);
    timerAttachInterrupt(step_timer, &onStepTimer);
    timerAlarm(step_timer, STEP_DELAY_US, true, 0);
  } else {
    timerStart(step_timer);
  }
}

void stepper_timer_stop() {
  if (step_timer)
    timerStop(step_timer);
  hold_motor_position();
}

// ═══════════════════════════════════════════════════════════════════════════════
// TFMini Plus OKUMA
// ═══════════════════════════════════════════════════════════════════════════════
float read_tfmini() {
  static float last_valid = 0.0f;

  while (tfSerial.available() > 0) {
    if (tfSerial.available() >= 9) {
      if (tfSerial.read() == 0x59) {
        if (tfSerial.peek() == 0x59) {
          tfSerial.read();

          uint8_t buf[7];
          tfSerial.readBytes(buf, 7);

          uint8_t ck = (0x59 + 0x59);
          for (int i = 0; i < 6; i++)
            ck += buf[i];

          if (ck == buf[6]) {
            uint16_t dist_cm = buf[0] | (buf[1] << 8);
            if (dist_cm > 2 && dist_cm <= 1200) {
              last_valid = dist_cm / 100.0f;
            }
          }
        }
      }
    } else {
      break;
    }
  }
  return last_valid;
}

// ═══════════════════════════════════════════════════════════════════════════════
// DC MOTOR KONTROLÜ
// ═══════════════════════════════════════════════════════════════════════════════
bool is_kicking_l = false;
bool is_kicking_r = false;
unsigned long kick_start_l = 0;
unsigned long kick_start_r = 0;
float last_left_cmd = 0.0f;
float last_right_cmd = 0.0f;

void drive_motors_off() {
  ledcWrite(MOT_L_PWM, 0);
  ledcWrite(MOT_R_PWM, 0);
  digitalWrite(MOT_L_IN1, LOW);
  digitalWrite(MOT_L_IN2, LOW);
  digitalWrite(MOT_R_IN1, LOW);
  digitalWrite(MOT_R_IN2, LOW);
  last_left_cmd = 0.0f;
  last_right_cmd = 0.0f;
  is_kicking_l = false;
  is_kicking_r = false;
}

void set_motors(float linear, float angular) {
  // Acil durdurma kilitliyse dön ve hiçbir şey yapma
  if (emergency_latch) {
    drive_motors_off();
    return;
  }

  float left = linear - (angular * WHEEL_BASE / 2.0f);
  float right = linear + (angular * WHEEL_BASE / 2.0f);

  unsigned long now = millis();

  // KICK: durustan harekete gecerken 100ms tam guc ver (statik surtunmeyi kir)
  if (fabsf(last_left_cmd) < 0.05f && fabsf(left) >= 0.05f) {
    is_kicking_l = true;
    kick_start_l = now;
  }
  if (is_kicking_l && (now - kick_start_l > 100))
    is_kicking_l = false;

  if (fabsf(last_right_cmd) < 0.05f && fabsf(right) >= 0.05f) {
    is_kicking_r = true;
    kick_start_r = now;
  }
  if (is_kicking_r && (now - kick_start_r > 100))
    is_kicking_r = false;

  last_left_cmd = left;
  last_right_cmd = right;

  int pwm_l = constrain((int)fabsf(left * 255.0f), 0, 255);
  // MIN PWM: kucuk DC motorlar 150 altinda stalling/bip yapar (battery 6-8V'da)
  if (pwm_l < 150 && pwm_l > 0)
    pwm_l = 150;
  if (is_kicking_l)
    pwm_l = 255;

  if (left > 0.05f) {
    digitalWrite(MOT_L_IN1, LOW);
    digitalWrite(MOT_L_IN2, HIGH);
  } else if (left < -0.05f) {
    digitalWrite(MOT_L_IN1, HIGH);
    digitalWrite(MOT_L_IN2, LOW);
  } else {
    digitalWrite(MOT_L_IN1, LOW);
    digitalWrite(MOT_L_IN2, LOW);
    pwm_l = 0;
  }
  ledcWrite(MOT_L_PWM, pwm_l);

  int pwm_r = constrain((int)fabsf(right * 255.0f), 0, 255);
  if (pwm_r < 150 && pwm_r > 0)
    pwm_r = 150;
  if (is_kicking_r)
    pwm_r = 255;

  if (right > 0.05f) {
    digitalWrite(MOT_R_IN1, HIGH);
    digitalWrite(MOT_R_IN2, LOW);
  } else if (right < -0.05f) {
    digitalWrite(MOT_R_IN1, LOW);
    digitalWrite(MOT_R_IN2, HIGH);
  } else {
    digitalWrite(MOT_R_IN1, LOW);
    digitalWrite(MOT_R_IN2, LOW);
    pwm_r = 0;
  }
  ledcWrite(MOT_R_PWM, pwm_r);
}

// ═══════════════════════════════════════════════════════════════════════════════
// L0 — ACİL ENGEL DURDURMA (her loop adiminda çalışır)
// ═══════════════════════════════════════════════════════════════════════════════
void safety_layer_check() {
  // Sadece "ileri" hareket niyetinde uygula.
  bool moving_forward = (target_linear > 0.05f) || (wander_phase == WP_DRIVE);
  if (!moving_forward)
    return;

  // KRITIK: TFMini sabit yone bakiyorsa (motor donmuyorsa) okuma anlamsizdir.
  // LiDAR sabit konumda kendi govdesini, kabloyu vs. gosterebilir → false alarm.
  // Sadece motor donerken (is_scanning=true) emniyet katmani aktif olsun.
  // Hareket sirasinda navigator zaten check_collision yapar (LaserScan ile).
  if (!is_scanning) {
    return;
  }

  static int near_count = 0;
  if (global_last_range > 0.0f && global_last_range < SAFETY_HALT_M) {
    near_count++;
  } else {
    near_count = 0;
  }
  if (near_count >= 3) {
    emergency_latch = true;
    emergency_latched_at = millis();
    drive_motors_off();
    Serial.println("[SAFETY] L0 acil durdurma!");
  }
}

// 1.5 saniye sonra acil durdurma kilidi otomatik kalkar (yeni engelden kaçınmak
// için robot 90° dönüp tekrar hareket edebilir)
void safety_layer_release_check() {
  if (emergency_latch && (millis() - emergency_latched_at > 1500)) {
    emergency_latch = false;
    Serial.println("[SAFETY] L0 release.");
  }
}

// ═══════════════════════════════════════════════════════════════════════════════
// L1 — OFFLINE WANDER (VFH-lite, agent kopukken çalışır)
// pub_ranges[180] -> 16 sektör histogramı; en geniş açık sektörü hedef alır.
// IMPROVED: IMU jiroskop ile kapali dongu donus + adaptif surus mesafesi.
// ═══════════════════════════════════════════════════════════════════════════════
// Wander state - IMU integral
volatile float wander_yaw_target_deg = 0.0f; // hedef donus acisi (derece)
volatile float wander_yaw_actual_deg = 0.0f; // entegre edilen actual donus
unsigned long wander_yaw_last_ms = 0;
float wander_open_distance_m = 0.0f; // secilen sektorun acikligi
int find_best_sector_from_pub_ranges() {
  // Her sektör boyunca min mesafe = sektörün engel mesafesidir.
  float sector_min[VFH_NUM_SECTORS];
  for (int s = 0; s < VFH_NUM_SECTORS; s++)
    sector_min[s] = 1e6f;
  for (int i = 0; i < PUBLISHED_RESOLUTION; i++) {
    int sec = (i * VFH_NUM_SECTORS) / PUBLISHED_RESOLUTION;
    float r = pub_ranges[i];
    if (r > 0.05f && r < sector_min[sec])
      sector_min[sec] = r;
  }

  // Acik sektorleri topla (engel olmayanlar)
  int open_secs[VFH_NUM_SECTORS];
  int open_count = 0;
  float max_open = 0.0f;
  int best_normal = -1;
  float best_open_v = 0.0f;
  for (int s = 0; s < VFH_NUM_SECTORS; s++) {
    if (sector_min[s] >= VFH_BLOCK_THRESHOLD_M) {
      open_secs[open_count++] = s;
      if (sector_min[s] > max_open)
        max_open = sector_min[s];
      if (sector_min[s] > best_open_v) {
        best_open_v = sector_min[s];
        best_normal = s;
      }
    }
  }
  if (open_count == 0)
    return -1; // tamami engel — caller 180 doner

  // ─── "Merkezde takilma" tespiti (sim ile bire bir) ──────────────────
  // Son N taramada da etrafin ayni acikligi ise — robot ortadayim, kesife
  // ihtiyac var: rastgele sektor sec, son sektor haric
  bool stuck_in_open_space = false;
  if (wander_recent_count >= WANDER_HISTORY_LEN) {
    float sum = 0.0f;
    for (int i = 0; i < WANDER_HISTORY_LEN; i++)
      sum += wander_recent_open[i];
    float avg = sum / WANDER_HISTORY_LEN;
    float var = 0.0f;
    for (int i = 0; i < WANDER_HISTORY_LEN; i++) {
      float d = wander_recent_open[i] - avg;
      var += d * d;
    }
    var /= WANDER_HISTORY_LEN;
    if (var < WANDER_OPEN_VARIANCE && max_open > WANDER_OPEN_MIN_M) {
      stuck_in_open_space = true;
    }
  }

  int chosen;
  if (stuck_in_open_space) {
    // Son secilen sektor haric rastgele
    int last_sec = wander_recent_count > 0
                       ? wander_recent_sectors[(wander_recent_idx - 1 +
                                                WANDER_HISTORY_LEN) %
                                               WANDER_HISTORY_LEN]
                       : -1;
    int candidates[VFH_NUM_SECTORS];
    int cn = 0;
    for (int i = 0; i < open_count; i++) {
      if (open_secs[i] != last_sec)
        candidates[cn++] = open_secs[i];
    }
    if (cn == 0) {
      // hepsi son sektorle ayni — sadece open_secs'ten al
      chosen = open_secs[esp_random() % open_count];
    } else {
      chosen = candidates[esp_random() % cn];
    }
    Serial.print("[WANDER] Merkez/acik alan -> rastgele sektor ");
    Serial.println(chosen);
  } else {
    chosen = best_normal;
  }

  // Tarihce guncelle
  wander_recent_sectors[wander_recent_idx] = chosen;
  wander_recent_open[wander_recent_idx] = max_open;
  wander_recent_idx = (wander_recent_idx + 1) % WANDER_HISTORY_LEN;
  if (wander_recent_count < WANDER_HISTORY_LEN)
    wander_recent_count++;

  return chosen;
}

void wander_kick_off() {
  // Tarama bittikten sonra 16 sektörden en güvenli olanı seç,
  // IMU jiroskop ile kapali dongu donus.
  int sec = find_best_sector_from_pub_ranges();
  if (sec < 0) {
    // Etrafın tamamı engelse 180° dön
    wander_phase = WP_TURN;
    wander_phase_started = millis();
    wander_yaw_target_deg = 180.0f;
    wander_yaw_actual_deg = 0.0f;
    wander_yaw_last_ms = millis();
    wander_open_distance_m = 0.5f;
    wander_target_speed_l = -WANDER_TURN_SPEED * WHEEL_BASE / 2.0f;
    wander_target_speed_r = WANDER_TURN_SPEED * WHEEL_BASE / 2.0f;
    Serial.println("[WANDER] tamami engel, 180 don.");
    return;
  }

  // Sektör 0..15 -> 0=ön, 4=sol, 8=arka, 12=sağ; en kısa açıdan dön.
  int signed_sec = sec;
  if (signed_sec >= VFH_NUM_SECTORS / 2)
    signed_sec -= VFH_NUM_SECTORS;
  // Sektor->derece: 360/16 = 22.5° per sector
  float target_deg = signed_sec * (360.0f / VFH_NUM_SECTORS);
  float w = (target_deg >= 0) ? WANDER_TURN_SPEED : -WANDER_TURN_SPEED;

  // Sektorun acikligini al (adaptif surus icin)
  float sector_min = 1e6f;
  for (int i = 0; i < PUBLISHED_RESOLUTION; i++) {
    int s = (i * VFH_NUM_SECTORS) / PUBLISHED_RESOLUTION;
    if (s == sec && pub_ranges[i] > 0.05f && pub_ranges[i] < sector_min) {
      sector_min = pub_ranges[i];
    }
  }
  wander_open_distance_m = (sector_min < 100.0f) ? sector_min : 1.0f;

  wander_phase = WP_TURN;
  wander_phase_started = millis();
  wander_yaw_target_deg = fabsf(target_deg);
  wander_yaw_actual_deg = 0.0f;
  wander_yaw_last_ms = millis();
  wander_target_speed_l = -w * WHEEL_BASE / 2.0f;
  wander_target_speed_r = w * WHEEL_BASE / 2.0f;
  Serial.print("[WANDER] sektor=");
  Serial.print(sec);
  Serial.print(" hedef_deg=");
  Serial.print(target_deg, 1);
  Serial.print(" aciklik=");
  Serial.print(wander_open_distance_m, 2);
  Serial.println("m");
}

void wander_step() {
  // Mod ya da öncelikleri devre dışıysa hareket etme.
  if (op_mode != OP_AUTONOMOUS) {
    wander_phase = WP_IDLE;
    return;
  }
  if (emergency_latch)
    return;

  unsigned long now = millis();

  switch (wander_phase) {
  case WP_IDLE:
    // Yeni tarama bekleniyor; tarama tamamlandıktan sonra wander_kick_off
    // çağrılacak (publish_scan sonrası).
    break;

  case WP_TURN: {
    // KAPALI DONGU: IMU jiroskopuyla integral edilen actual donus, hedefe
    // ulasinca dur
    float gyro_z_dps =
        mpu.getGyroX(); // IMU yaw axis (firmware mounting: ROS Z = MPU X)
    unsigned long dt_ms = now - wander_yaw_last_ms;
    wander_yaw_last_ms = now;
    wander_yaw_actual_deg += fabsf(gyro_z_dps) * (dt_ms / 1000.0f);

    float angular =
        (wander_target_speed_r - wander_target_speed_l) / WHEEL_BASE;
    set_motors(0.0f, angular);

    // Hedef aciya ulastiysak veya max 1.5s gectiyse dur
    if (wander_yaw_actual_deg >= wander_yaw_target_deg ||
        now - wander_phase_started > 1500) {
      Serial.print("[WANDER] turn done, actual=");
      Serial.print(wander_yaw_actual_deg, 1);
      Serial.println("deg");
      drive_motors_off();
      delay(50); // motor relaxation
      wander_phase = WP_DRIVE;
      wander_phase_started = now;
    }
    break;
  }

  case WP_DRIVE: {
    // ADAPTIF SURUS: secilen sektorun acikligi kadar surur (max 1500ms)
    // Hizla mesafeden zaman cikar: t_ms = (mesafe / hiz) * 1000 - safety_margin
    float drive_distance =
        wander_open_distance_m * 0.6f; // %60 git, %40 guvenlik
    if (drive_distance < 0.15f)
      drive_distance = 0.15f;
    if (drive_distance > 1.5f)
      drive_distance = 1.5f;
    unsigned long drive_ms =
        (unsigned long)((drive_distance / WANDER_LINEAR_SPEED) * 1000.0f);
    if (drive_ms > 1500)
      drive_ms = 1500;

    set_motors(WANDER_LINEAR_SPEED, 0.0f);
    if (now - wander_phase_started > drive_ms) {
      drive_motors_off();
      wander_phase = WP_WAIT_SCAN;
      wander_phase_started = now;
    }
    break;
  }

  case WP_WAIT_SCAN:
    // Tarama bitince publish_scan içinde wander_kick_off tekrar çağrılır.
    drive_motors_off();
    break;
  }
}

// ═══════════════════════════════════════════════════════════════════════════════
// MOTOR GÜNCELLEME — komut zaman aşımı + öncelikli mod
// ═══════════════════════════════════════════════════════════════════════════════
void update_motors() {
  unsigned long now = millis();

  if (emergency_latch) {
    drive_motors_off();
    return;
  }

  if (op_mode == OP_E_STOP) {
    drive_motors_off();
    return;
  }

  if (op_mode == OP_MANUAL) {
    // 3 saniye komut gelmezse: motorlari durdur + AUTONOMOUS'a don
    // (kullanici WASD birakti, navigator devralabilsin)
    if (now - last_cmd_time > 3000) {
      drive_motors_off();
      op_mode = OP_AUTONOMOUS;
      Serial.println("[MODE] MANUAL -> AUTONOMOUS (komut yok)");
      return;
    }
    if (now - last_cmd_time > 500) {
      drive_motors_off();
      return;
    }
    set_motors(target_linear, target_angular);
    return;
  }

  // OP_AUTONOMOUS: Navigator bağlıysa cmd_vel direkt uygulanır (otonom komut).
  // Navigator bağlı değilse ve cmd_vel geldiyse de uygula (kısa süreli
  // override).
  if (now - last_cmd_time < 500) {
    set_motors(target_linear, target_angular);
    return;
  }

  // PC sessizse wander modu kontrolü zaten wander_step()'te yapılıyor
}

// ═══════════════════════════════════════════════════════════════════════════════
// LaserScan YAYINLAMA
// ═══════════════════════════════════════════════════════════════════════════════
void publish_scan() {
  for (int i = 0; i < NUM_SCAN_POINTS; i++) {
    if (raw_ranges[i] < 0.05f) {
      int prev_idx = -1, next_idx = -1;
      for (int j = i - 1; j >= 0; j--) {
        if (raw_ranges[j] >= 0.05f) {
          prev_idx = j;
          break;
        }
      }
      for (int j = i + 1; j < NUM_SCAN_POINTS; j++) {
        if (raw_ranges[j] >= 0.05f) {
          next_idx = j;
          break;
        }
      }

      if (prev_idx != -1 && next_idx != -1) {
        float diff = fabsf(raw_ranges[prev_idx] - raw_ranges[next_idx]);
        if (diff <= INTERPOLATION_THRESHOLD) {
          float step = (raw_ranges[next_idx] - raw_ranges[prev_idx]) /
                       (next_idx - prev_idx);
          raw_ranges[i] = raw_ranges[prev_idx] + step * (i - prev_idx);
        }
      }
    }
  }

  // Downsample + INVALID -> +inf (Cartographer "no return" sayar; 0.0
  // yayinlamak robot etrafinda phantom engel yaratir!) 0.25m altindaki olcumler
  // robot kendi govdesi/lidar montaji sayilir → atilir.
  for (int i = 0; i < PUBLISHED_RESOLUTION; i++) {
    int src_idx = i * NUM_SCAN_POINTS / PUBLISHED_RESOLUTION;
    float r = raw_ranges[src_idx];
    if (r < 0.25f) {
      pub_ranges[i] = INFINITY;
    } else {
      pub_ranges[i] = r;
    }
  }

  int64_t now_ns = rmw_uros_epoch_nanos();
  scan_msg.header.stamp.sec = (int32_t)(now_ns / 1000000000LL);
  scan_msg.header.stamp.nanosec = (uint32_t)(now_ns % 1000000000LL);
  scan_msg.header.frame_id.data = (char *)"laser_frame";
  scan_msg.header.frame_id.size = 11;
  scan_msg.header.frame_id.capacity = 12;

  scan_msg.angle_min = 0.0;
  scan_msg.angle_increment = (2 * M_PI) / PUBLISHED_RESOLUTION;
  scan_msg.angle_max = scan_msg.angle_increment * (PUBLISHED_RESOLUTION - 1);
  scan_msg.range_min = 0.25;
  scan_msg.range_max = 8.0;
  scan_msg.scan_time = 0.0;
  scan_msg.time_increment = 0.0;

  scan_msg.ranges.data = pub_ranges;
  scan_msg.ranges.size = PUBLISHED_RESOLUTION;
  scan_msg.ranges.capacity = PUBLISHED_RESOLUTION;

  scan_msg.intensities.data = NULL;
  scan_msg.intensities.size = 0;
  scan_msg.intensities.capacity = 0;

  rcl_publish(&scan_pub, &scan_msg, NULL);
}

// ═══════════════════════════════════════════════════════════════════════════════
// IMU YAYINLAMA
// ═══════════════════════════════════════════════════════════════════════════════
void publish_imu() {
  int64_t now_ns = rmw_uros_epoch_nanos();
  imu_msg.header.stamp.sec = (int32_t)(now_ns / 1000000000LL);
  imu_msg.header.stamp.nanosec = (uint32_t)(now_ns % 1000000000LL);
  imu_msg.header.frame_id.data = (char *)"imu_link";
  imu_msg.header.frame_id.size = 8;
  imu_msg.header.frame_id.capacity = 9;

  // MPU6050 monte: MPU.X yukari (=ROS Z), MPU.Y sol (=ROS Y), MPU.Z geri (=-ROS
  // X)
  imu_msg.linear_acceleration.x = -mpu.getAccZ() * GRAVITY_CONSTANT;
  imu_msg.linear_acceleration.y = mpu.getAccY() * GRAVITY_CONSTANT;
  imu_msg.linear_acceleration.z = mpu.getAccX() * GRAVITY_CONSTANT;

  // YAW = ROS Z ekseni etrafi = MPU X ekseni etrafi (yukari bakan eksen)
  float raw_yaw = mpu.getGyroX() * DEG_TO_RAD;
  if (fabsf(raw_yaw) < GYRO_DEADZONE)
    raw_yaw = 0.0f;

  imu_msg.angular_velocity.x = -mpu.getGyroZ() * DEG_TO_RAD;
  imu_msg.angular_velocity.y = mpu.getGyroY() * DEG_TO_RAD;
  imu_msg.angular_velocity.z = raw_yaw;

  imu_msg.orientation_covariance[0] = -1.0;
  imu_msg.angular_velocity_covariance[0] = 0.01;
  imu_msg.angular_velocity_covariance[4] = 0.01;
  imu_msg.angular_velocity_covariance[8] = 0.01;
  imu_msg.linear_acceleration_covariance[0] = 0.1;
  imu_msg.linear_acceleration_covariance[4] = 0.1;
  imu_msg.linear_acceleration_covariance[8] = 0.1;

  rcl_publish(&imu_pub, &imu_msg, NULL);
}

// ═══════════════════════════════════════════════════════════════════════════════
// /robot_mode YAYINLAMA (1 Hz)
// ═══════════════════════════════════════════════════════════════════════════════
void publish_mode() {
  const char *m = "AUTONOMOUS";
  if (op_mode == OP_E_STOP)
    m = "E_STOP";
  if (op_mode == OP_MANUAL)
    m = "MANUAL";
  if (emergency_latch)
    m = "SAFETY_HALT";
  size_t n = strlen(m);
  if (n > sizeof(mode_msg_buf) - 1)
    n = sizeof(mode_msg_buf) - 1;
  memcpy(mode_msg_buf, m, n);
  mode_msg_buf[n] = '\0';
  mode_msg.data.data = mode_msg_buf;
  mode_msg.data.size = n;
  mode_msg.data.capacity = sizeof(mode_msg_buf);
  rcl_publish(&mode_pub, &mode_msg, NULL);
}

// ═══════════════════════════════════════════════════════════════════════════════
// ROS2 CALLBACK'LER
// ═══════════════════════════════════════════════════════════════════════════════
void twist_callback(const void *msgin) {
  const geometry_msgs__msg__Twist *msg =
      (const geometry_msgs__msg__Twist *)msgin;
  target_linear = (float)msg->linear.x;
  target_angular = (float)msg->angular.z;
  last_cmd_time = millis();
  // Mod degisikligi YOK — robot daima AUTONOMOUS, gelen cmd_vel uygulanir.
  if (fabsf(target_linear) > 0.01f || fabsf(target_angular) > 0.01f) {
    wander_phase = WP_IDLE;  // sadece offline wander'i durdur
  }
}

void scan_ctrl_callback(const void *msgin) {
  const std_msgs__msg__Bool *msg = (const std_msgs__msg__Bool *)msgin;
  bool requested = msg->data;

  // KRITIK: Navigator periyodik resync (her 2sn) yayinliyor. Eger zaten
  // istenen durumdaysak HICBIR SEY YAPMA — yoksa raw_ranges resetlenir,
  // timer restart olur, scan hicbir zaman tam turu tamamlayamaz.
  if (requested == scanning_active) {
    return;
  }

  scanning_active = requested;

  if (scanning_active) {
    drive_motors_off();
    // current_step, step_dir, stepPhase RESETLENMIYOR (kablo bogulma fix).
    isr_step_count = 0;
    for (int i = 0; i < NUM_SCAN_POINTS; i++)
      raw_ranges[i] = 0.0f;
    scan_start_nanos = rmw_uros_epoch_nanos();
    while (tfSerial.available())
      tfSerial.read();
    is_scanning = true;
    inter_scan_pause = false;
    stepper_timer_start();
    Serial.print("[SCAN] Started, step=");
    Serial.print(current_step);
    Serial.print(" dir=");
    Serial.println(step_dir);
  } else {
    is_scanning = false;
    stepper_timer_stop();
    Serial.println("[SCAN] Stopped by navigator");
  }
}

// ═══════════════════════════════════════════════════════════════════════════════
// MICRO-ROS ENTITY
// ═══════════════════════════════════════════════════════════════════════════════
bool create_entities() {
  allocator = rcl_get_default_allocator();

  rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
  if (rcl_init_options_init(&init_options, allocator) != RCL_RET_OK)
    return false;
  if (rclc_support_init_with_options(&support, 0, NULL, &init_options,
                                     &allocator) != RCL_RET_OK)
    return false;
  if (rclc_node_init_default(&node, "sentrio_esp32", "", &support) !=
      RCL_RET_OK)
    return false;

  if (rclc_publisher_init_default(
          &scan_pub, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan),
          "/scan") != RCL_RET_OK)
    return false;

  if (rclc_publisher_init_default(
          &imu_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
          "/imu/data_raw") != RCL_RET_OK)
    return false;

  if (rclc_publisher_init_default(
          &mode_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
          "/robot_mode") != RCL_RET_OK)
    return false;

  if (rclc_subscription_init_default(
          &twist_sub, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
          "/cmd_vel") != RCL_RET_OK)
    return false;

  if (rclc_subscription_init_default(
          &scan_ctrl_sub, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
          "/scan_control") != RCL_RET_OK)
    return false;

  if (rclc_executor_init(&executor, &support.context, 2, &allocator) !=
      RCL_RET_OK)
    return false;
  rclc_executor_add_subscription(&executor, &twist_sub, &twist_msg,
                                 &twist_callback, ON_NEW_DATA);
  rclc_executor_add_subscription(&executor, &scan_ctrl_sub, &scan_ctrl_msg,
                                 &scan_ctrl_callback, ON_NEW_DATA);

  return true;
}

void destroy_entities() {
  rcl_subscription_fini(&twist_sub, &node);
  rcl_subscription_fini(&scan_ctrl_sub, &node);
  rcl_publisher_fini(&scan_pub, &node);
  rcl_publisher_fini(&imu_pub, &node);
  rcl_publisher_fini(&mode_pub, &node);
  rclc_executor_fini(&executor);
  rcl_node_fini(&node);
  rclc_support_fini(&support);
}

void led_blink(int interval_ms) {
  unsigned long now = millis();
  if (now - last_led_time >= (unsigned long)interval_ms) {
    led_state = !led_state;
    digitalWrite(ONBOARD_LED, led_state);
    last_led_time = now;
  }
}

// ═══════════════════════════════════════════════════════════════════════════════
// SETUP
// ═══════════════════════════════════════════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println(
      "\n[SENTRIO] Firmware v1.1 (half-step + autonomy) baslatiliyor...");

  pinMode(ONBOARD_LED, OUTPUT);
  digitalWrite(ONBOARD_LED, LOW);

  for (int i = 0; i < 4; i++) {
    pinMode(stepPins[i], OUTPUT);
    digitalWrite(stepPins[i], LOW);
  }

  pinMode(MOT_L_IN1, OUTPUT);
  pinMode(MOT_L_IN2, OUTPUT);
  pinMode(MOT_R_IN1, OUTPUT);
  pinMode(MOT_R_IN2, OUTPUT);
  pinMode(MOT_STBY, OUTPUT);
  digitalWrite(MOT_STBY, HIGH);

  ledcAttach(MOT_L_PWM, 5000, 8);
  ledcAttach(MOT_R_PWM, 5000, 8);
  drive_motors_off();

  Wire.begin(21, 22);
  Wire.setClock(400000);
  mpu.begin();
  // Motorlari kapali tut, titresimi onle
  drive_motors_off();
  release_motor();
  Serial.println(
      "[MPU6050] Kalibrasyon basliyor (3sn)... robotu HAREKETSIZ tutun!");
  delay(2000); // sensorin oturmasi icin bekle
  mpu.calcOffsets();
  delay(500);
  // 2. tur kalibrasyon - daha hassas
  mpu.calcOffsets();
  Serial.print("[MPU6050] Kalibrasyon tamamlandi. GyroX off=");
  Serial.print(mpu.getGyroXoffset(), 3);
  Serial.print(" GyroY=");
  Serial.print(mpu.getGyroYoffset(), 3);
  Serial.print(" GyroZ=");
  Serial.println(mpu.getGyroZoffset(), 3);

  tfSerial.begin(115200, SERIAL_8N1, TFMINI_RX, TFMINI_TX);
  delay(100);
  while (tfSerial.available())
    tfSerial.read();

  for (int i = 0; i < NUM_SCAN_POINTS; i++)
    raw_ranges[i] = 0.0f;

  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  Serial.print("[WiFi] Baglaniliyor: ");
  Serial.println(WIFI_SSID);
  unsigned long wifi_start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - wifi_start < 15000) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("[WiFi] Baglandi! IP: ");
    Serial.println(WiFi.localIP());
    set_microros_wifi_transports(WIFI_SSID, WIFI_PASS, AGENT_IP, AGENT_PORT);
    delay(2000);
    ros_state = WAITING_AGENT;
  } else {
    Serial.println("[WiFi] BAGLANTI BASARISIZ - Offline modda baslatiliyor.");
    ros_state = AGENT_DISCONNECTED;
  }

  op_mode = OP_AUTONOMOUS;
  Serial.println("[SENTRIO] Setup tamamlandi.");
}

// ═══════════════════════════════════════════════════════════════════════════════
// LOOP
// ═══════════════════════════════════════════════════════════════════════════════
void loop() {
  unsigned long now = millis();

  // 1. TFMini her döngüde poll edilir; en güncel mesafe global_last_range'da
  float current_range = read_tfmini();
  if (current_range > 0.0f) {
    global_last_range = current_range;
  }

  // 2. MPU6050 her döngüde update edilir (jiroskop integrasyonu için zorunlu)
  mpu.update();

  // 3. L0 emniyet katmanı her döngüde çalışır
  safety_layer_check();
  safety_layer_release_check();

  switch (ros_state) {

  case WAITING_AGENT:
    led_blink(500);
    if (rmw_uros_ping_agent(200, 1) == RMW_RET_OK) {
      ros_state = AGENT_AVAILABLE;
      Serial.println("[ROS] Agent bulundu!");
    }
    // Agent yoksa wander aktif (zaten kalıcı offline mode)
    wander_step();
    update_motors();
    break;

  case AGENT_AVAILABLE:
    led_blink(100);
    if (create_entities()) {
      Serial.println("[ROS] Baglandi!");
      digitalWrite(ONBOARD_LED, HIGH);
      connect_time = millis();

      for (int i = 0; i < 3; i++) {
        rmw_uros_sync_session(1000);
        if (rmw_uros_epoch_nanos() > 10000000000LL) {
          Serial.println("[ROS] Zaman senkronizasyonu BASARILI!");
          break;
        }
        Serial.println("[ROS] Zaman senkronizasyonu denendi...");
        delay(10);
      }

      ros_state = AGENT_CONNECTED;

      current_step = 0;
      step_dir = 1;
      isr_step_dir = 1;
      stepPhase = 0;
      isr_step_count = 0;
      for (int i = 0; i < NUM_SCAN_POINTS; i++)
        raw_ranges[i] = 0.0f;
      scan_start_nanos = rmw_uros_epoch_nanos();

      while (tfSerial.available())
        tfSerial.read();

      is_scanning = true;
      scanning_active = true;
      op_mode = OP_AUTONOMOUS; // bağlanınca sıfırla, navigator yönlendirsin
      wander_phase = WP_IDLE;
      stepper_timer_start();
      Serial.println("[SCAN] Ilk tarama basladi.");
    } else {
      ros_state = WAITING_AGENT;
      Serial.println("[ROS] Entity olusturulamadi, tekrar deneniyor...");
    }
    break;

  case AGENT_CONNECTED: {
    if (millis() - connect_time > 8000) {
      if (rmw_uros_ping_agent(1000, 3) != RMW_RET_OK) {
        Serial.println("[ROS] Agent kaybedildi! Offline mod.");
        stepper_timer_stop();
        destroy_entities();
        op_mode = OP_AUTONOMOUS;
        wander_phase = WP_IDLE;
        // KRITIK: is_scanning ve scanning_active'i KORUYORUZ.
        // Navigator scan_ctrl=False yayinladiysa robot duruyor olmali.
        // AGENT_DISCONNECTED gecisi tarama durumunu degistirmemeli.
        // Tarama durumu son navigator komutunu yansitir; reconnect olunca
        // navigator periyodik resync ile dogru durumu yeniden gonderir.
        if (is_scanning) {
          inter_scan_pause = false;
          for (int i = 0; i < NUM_SCAN_POINTS; i++)
            raw_ranges[i] = 0.0f;
          while (tfSerial.available())
            tfSerial.read();
          stepper_timer_start();
        }
        ros_state = AGENT_DISCONNECTED;
        break;
      }
    }

    static unsigned long last_imu = 0;
    static unsigned long last_mode = 0;
    // 50ms = 20 Hz IMU — Cartographer extrapolation icin yeterli (UDP loss
    // kompanze)
    if (now - last_imu >= 50) {
      last_imu = now;
      publish_imu();
    }
    if (now - last_mode >= 500) {
      last_mode = now;
      publish_mode();
    }

    update_motors();

    // Tarama: stepper ISR ilerletti mi?
    if (is_scanning && !inter_scan_pause) {
      int steps_taken = 0;
      portENTER_CRITICAL(&step_mux);
      steps_taken = isr_step_count;
      isr_step_count = 0;
      portEXIT_CRITICAL(&step_mux);

      if (steps_taken > 0) {
        float range = global_last_range;
        int prev_step = current_step;
        current_step += step_dir * steps_taken;

        int from_idx =
            constrain((abs(prev_step) * NUM_SCAN_POINTS) / STEPS_PER_REV, 0,
                      NUM_SCAN_POINTS - 1);
        int to_idx =
            constrain((abs(current_step) * NUM_SCAN_POINTS) / STEPS_PER_REV, 0,
                      NUM_SCAN_POINTS - 1);
        int lo = min(from_idx, to_idx);
        int hi = max(from_idx, to_idx);
        for (int i = lo; i <= hi; i++) {
          if (range > 0.05f || raw_ranges[i] < 0.05f) {
            raw_ranges[i] = range;
          }
        }

        bool scan_done = (step_dir > 0 && current_step >= STEPS_PER_REV) ||
                         (step_dir < 0 && current_step <= 0);

        if (scan_done) {
          stepper_timer_stop();
          publish_scan();

          step_dir *= -1;
          isr_step_dir = step_dir;
          isr_step_count = 0;

          for (int i = 0; i < NUM_SCAN_POINTS; i++)
            raw_ranges[i] = 0.0f;
          scan_start_nanos = rmw_uros_epoch_nanos();

          // Non-blocking inter-scan pause
          inter_scan_pause = true;
          pause_started_at = now;
          Serial.print("[SCAN] Tamamlandi. Yeni yon: ");
          Serial.println(step_dir);
        }
      }
    }
    // Inter-scan pause süresi geçti mi?
    if (inter_scan_pause && (now - pause_started_at >= INTER_SCAN_PAUSE_MS)) {
      inter_scan_pause = false;
      if (scanning_active) {
        while (tfSerial.available())
          tfSerial.read();
        stepper_timer_start();
      }
    }

    rclc_executor_spin_some(&executor, RCL_MS_TO_NS(1));
    break;
  }

  case AGENT_DISCONNECTED: {
    led_blink(500);

    // Offline mode: ESP32 kendi başına tara + L1 wander uygula
    if (is_scanning && !inter_scan_pause) {
      int steps_taken = 0;
      portENTER_CRITICAL(&step_mux);
      steps_taken = isr_step_count;
      isr_step_count = 0;
      portEXIT_CRITICAL(&step_mux);

      if (steps_taken > 0) {
        float range = global_last_range;
        int prev_step = current_step;
        current_step += step_dir * steps_taken;
        int from_idx =
            constrain((abs(prev_step) * NUM_SCAN_POINTS) / STEPS_PER_REV, 0,
                      NUM_SCAN_POINTS - 1);
        int to_idx =
            constrain((abs(current_step) * NUM_SCAN_POINTS) / STEPS_PER_REV, 0,
                      NUM_SCAN_POINTS - 1);
        int lo = min(from_idx, to_idx);
        int hi = max(from_idx, to_idx);
        for (int i = lo; i <= hi; i++) {
          if (range > 0.05f || raw_ranges[i] < 0.05f)
            raw_ranges[i] = range;
        }

        bool scan_done = (step_dir > 0 && current_step >= STEPS_PER_REV) ||
                         (step_dir < 0 && current_step <= 0);

        if (scan_done) {
          stepper_timer_stop();
          // Offline modda publish_scan'ı çağıramayız (entity yok). Bunun
          // yerine raw_ranges'ı pub_ranges'a kopyala ve VFH'yi besle.
          for (int i = 0; i < PUBLISHED_RESOLUTION; i++) {
            int src_idx = i * NUM_SCAN_POINTS / PUBLISHED_RESOLUTION;
            pub_ranges[i] = raw_ranges[src_idx];
          }
          wander_kick_off(); // L1: en güvenli sektöre git
          step_dir *= -1;
          isr_step_dir = step_dir;
          isr_step_count = 0;
          for (int i = 0; i < NUM_SCAN_POINTS; i++)
            raw_ranges[i] = 0.0f;
          inter_scan_pause = true;
          pause_started_at = now;
        }
      }
    }
    if (inter_scan_pause && (now - pause_started_at >= INTER_SCAN_PAUSE_MS)) {
      inter_scan_pause = false;
      while (tfSerial.available())
        tfSerial.read();
      stepper_timer_start();
    }

    // L1 wander adımları
    wander_step();

    // Periyodik agent reconnect denemesi
    static unsigned long last_reconnect_try = 0;
    if (now - last_reconnect_try > 2000) {
      last_reconnect_try = now;
      if (rmw_uros_ping_agent(200, 1) == RMW_RET_OK) {
        Serial.println("[ROS] Tekrar baglaniliyor...");
        stepper_timer_stop();
        ros_state = WAITING_AGENT;
      }
    }
    break;
  }
  }
}
