/*
 * SENTRIO V2 — ESP32 Firmware (saf veri/aktuator katmani)
 * ============================================================================
 * Donanim (degismedi, V1 ile birebir uyumlu):
 *   - ESP32-WROOM-32D
 *   - TFMini Plus (UART2: GPIO16=RX, GPIO17=TX)  -> tek isin LiDAR
 *   - MPU6050 (I2C: GPIO21=SDA, GPIO22=SCL)      -> IMU
 *   - 28BYJ-48 step motor + ULN2003               -> LiDAR'i 360 derece dondurur
 *     Pinler: GPIO13, 12, 14, 27  (half-step)
 *   - 2x DC motor + TB6612FNG                     -> diff-drive
 *     Sol : PWMA=GPIO32, IN1=25, IN2=26
 *     Sag : PWMB=GPIO23, IN1=33, IN2=19
 *     STBY=GPIO5 (daima HIGH)
 *   - Onboard LED: GPIO2 (status)
 *
 * V1'e gore degisiklikler:
 *   * "Akilli" ESP32 yok. Mod FSM, offline wander, navigator kontrol
 *     callback'leri kaldirildi. ESP32 artik:
 *        1) /scan, /imu/data_raw, /robot_status YAYINLAR
 *        2) /cmd_vel, /scan_enable ABONE
 *        3) Donanim emniyeti (TFMini < 18cm + ileri komut -> 1.5s halt)
 *     Bunun disinda hicbir karari kendi vermez. Tum "auto"/"manual"
 *     mantik PC'de cmd_vel_mux + navigator dugumlerinde.
 *   * Kod core ayrimi netlesti:
 *       Core 0: WiFi + micro-ROS executor + scan/imu/status publish
 *       Core 1: Step ISR + TFMini polling + IMU update + motor PWM
 *   * Continuous scanning default ON. /scan_enable false gelirse durur.
 *   * Kablo bogulma fix: tarama sonu step yon ters cevrilir.
 *
 * Calisma akisi (PC tarafinda):
 *   ESP32 -> micro_ros_agent (UDP/8888) -> Cartographer -> /map + TF
 *   PC navigator /cmd_vel uretir, ESP32 motorlari surer.
 * ============================================================================
 */

#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <HardwareSerial.h>
#include <math.h>

#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>

#include <sensor_msgs/msg/laser_scan.h>
#include <sensor_msgs/msg/imu.h>
#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/string.h>

#include <MPU6050_light.h>

#include "wifi_config.h"

// ───────────────────────────────────────────────────────────────────────────
// PIN TANIMLARI
// ───────────────────────────────────────────────────────────────────────────
#define TFMINI_RX     16
#define TFMINI_TX     17
#define STEP_IN1      13
#define STEP_IN2      12
#define STEP_IN3      14
#define STEP_IN4      27
#define MOT_L_PWM     32
#define MOT_L_IN1     25
#define MOT_L_IN2     26
#define MOT_R_PWM     23
#define MOT_R_IN1     33
#define MOT_R_IN2     19
#define MOT_STBY       5
#define ONBOARD_LED    2

// ───────────────────────────────────────────────────────────────────────────
// SABITLER
// ───────────────────────────────────────────────────────────────────────────
// 28BYJ-48 redüksiyon ~1/63.68. Half-step modunda 32 * 2 * 63.68 ~= 4076.
// 4096 hata birikimi → kablo bogulma. 4076 kullaniyoruz.
static const int   STEPS_PER_REV       = 4076;
static const int   NUM_SCAN_POINTS     = 200;     // ham bin sayisi
static const int   PUBLISHED_RES       = 180;     // /scan icin downsample
static const float INTERPOLATE_TH      = 0.5f;    // m, yakin komsular arasinda doldur
static const uint32_t STEP_DELAY_US    = 3000;    // 333 Hz half-step
static const uint32_t INTER_SCAN_MS    = 250;     // surekli tarama icin kisa pause
static const float GRAVITY             = 9.806f;
static const float WHEEL_BASE          = 0.16f;
static const float SAFETY_HALT_M       = 0.40f;   // L0: bu mesafenin altinda dur (MIN_RANGE'den buyuk olmali)
static const uint32_t SAFETY_LATCH_MS  = 1500;    // L0 latch suresi
static const uint32_t CMD_VEL_TIMEOUT  = 500;     // ms, komut gelmezse motorlari kes
static const float    MIN_RANGE        = 0.25f;   // m, bu altindaki olcum robot govdesi
static const float    MAX_RANGE        = 8.0f;    // m, TFMini Plus

// ───────────────────────────────────────────────────────────────────────────
// GLOBAL ROS NESNELERI
// ───────────────────────────────────────────────────────────────────────────
HardwareSerial tfSerial(2);
MPU6050 mpu(Wire);

rcl_publisher_t  scan_pub;
rcl_publisher_t  imu_pub;
rcl_publisher_t  status_pub;
rcl_subscription_t cmd_vel_sub;
rcl_subscription_t scan_enable_sub;

sensor_msgs__msg__LaserScan  scan_msg;
sensor_msgs__msg__Imu        imu_msg;
geometry_msgs__msg__Twist    cmd_vel_msg;
std_msgs__msg__Bool          scan_enable_msg;
std_msgs__msg__String        status_msg;

char status_buf[160];

rclc_executor_t  executor;
rclc_support_t   support;
rcl_allocator_t  allocator;
rcl_node_t       node;

enum AgentState { AG_WAIT, AG_AVAILABLE, AG_CONNECTED, AG_LOST };
AgentState agent_state = AG_WAIT;
unsigned long last_blink_ms = 0;
bool led_on = false;
unsigned long agent_connected_ms = 0;

// ───────────────────────────────────────────────────────────────────────────
// SENSOR DEGISKENLERI
// ───────────────────────────────────────────────────────────────────────────
volatile float global_last_range = 0.0f;       // en son TFMini okuma (m)
float raw_ranges[NUM_SCAN_POINTS];
float pub_ranges[PUBLISHED_RES];

// ───────────────────────────────────────────────────────────────────────────
// STEP MOTOR (HALF-STEP)
// ───────────────────────────────────────────────────────────────────────────
const int stepPins[4] = { STEP_IN1, STEP_IN2, STEP_IN3, STEP_IN4 };
const uint8_t halfstep_seq[8][4] = {
  {1,0,0,0}, {1,1,0,0}, {0,1,0,0}, {0,1,1,0},
  {0,0,1,0}, {0,0,1,1}, {0,0,0,1}, {1,0,0,1}
};
volatile int  stepPhase    = 0;
volatile int  step_dir     = +1;   // +1 veya -1, her tarama sonu ters
volatile int  current_step = 0;    // 0..STEPS_PER_REV
volatile bool scan_active  = true; // /scan_enable
volatile bool scanning_now = true; // aktif tarama var mi (inter-scan pause hariç)
volatile uint32_t isr_step_count = 0;

hw_timer_t* step_timer = nullptr;
portMUX_TYPE step_mux  = portMUX_INITIALIZER_UNLOCKED;

void apply_phase(int phase) {
  for (int i = 0; i < 4; i++) {
    digitalWrite(stepPins[i], halfstep_seq[phase][i] ? HIGH : LOW);
  }
}

void hold_motor_position() { apply_phase(stepPhase); }
void release_motor()       { for (int i = 0; i < 4; i++) digitalWrite(stepPins[i], LOW); }

void IRAM_ATTR onStepTimer() {
  if (!scanning_now) return;
  stepPhase += step_dir;
  if (stepPhase > 7) stepPhase = 0;
  if (stepPhase < 0) stepPhase = 7;
  for (int i = 0; i < 4; i++) {
    digitalWrite(stepPins[i], halfstep_seq[stepPhase][i] ? HIGH : LOW);
  }
  portENTER_CRITICAL_ISR(&step_mux);
  isr_step_count++;
  portEXIT_CRITICAL_ISR(&step_mux);
}

void stepper_start() {
  if (!step_timer) {
    step_timer = timerBegin(1000000);
    timerAttachInterrupt(step_timer, &onStepTimer);
    timerAlarm(step_timer, STEP_DELAY_US, true, 0);
  } else {
    timerStart(step_timer);
  }
}
void stepper_stop()  { if (step_timer) timerStop(step_timer); hold_motor_position(); }

// ───────────────────────────────────────────────────────────────────────────
// TFMINI PLUS UART OKUMA (115200, 9-byte paket)
// ───────────────────────────────────────────────────────────────────────────
float read_tfmini() {
  static float last_valid = 0.0f;
  while (tfSerial.available() >= 9) {
    if (tfSerial.read() != 0x59) continue;
    if (tfSerial.peek() != 0x59) continue;
    tfSerial.read();
    uint8_t buf[7];
    tfSerial.readBytes(buf, 7);
    uint8_t ck = (0x59 + 0x59);
    for (int i = 0; i < 6; i++) ck += buf[i];
    if (ck == buf[6]) {
      uint16_t cm = buf[0] | (buf[1] << 8);
      if (cm > 2 && cm <= 1200) last_valid = cm / 100.0f;
    }
  }
  return last_valid;
}

// ───────────────────────────────────────────────────────────────────────────
// DC MOTOR (DIFF-DRIVE, TB6612FNG)
// ───────────────────────────────────────────────────────────────────────────
volatile float target_linear  = 0.0f;
volatile float target_angular = 0.0f;
unsigned long  last_cmd_ms    = 0;

bool  is_kicking_l = false, is_kicking_r = false;
unsigned long kick_l_ms = 0, kick_r_ms = 0;
float last_left = 0.0f, last_right = 0.0f;

// L0 acil durdurma latch'i
volatile bool emergency_latch  = false;
unsigned long emergency_until  = 0;

void drive_off() {
  ledcWrite(MOT_L_PWM, 0);
  ledcWrite(MOT_R_PWM, 0);
  digitalWrite(MOT_L_IN1, LOW); digitalWrite(MOT_L_IN2, LOW);
  digitalWrite(MOT_R_IN1, LOW); digitalWrite(MOT_R_IN2, LOW);
  last_left = 0.0f; last_right = 0.0f;
  is_kicking_l = false; is_kicking_r = false;
}

void set_motors(float linear, float angular) {
  if (emergency_latch) { drive_off(); return; }

  float left  = linear - (angular * WHEEL_BASE / 2.0f);
  float right = linear + (angular * WHEEL_BASE / 2.0f);
  unsigned long now = millis();

  // KICK: durustan harekete 100ms tam guc → static surtunme kirilir
  if (fabsf(last_left)  < 0.05f && fabsf(left)  >= 0.05f) { is_kicking_l = true; kick_l_ms = now; }
  if (fabsf(last_right) < 0.05f && fabsf(right) >= 0.05f) { is_kicking_r = true; kick_r_ms = now; }
  if (is_kicking_l && (now - kick_l_ms > 100)) is_kicking_l = false;
  if (is_kicking_r && (now - kick_r_ms > 100)) is_kicking_r = false;
  last_left = left; last_right = right;

  // Sol motor
  int pwm_l = constrain((int)fabsf(left * 255.0f), 0, 255);
  if (pwm_l > 0 && pwm_l < 150) pwm_l = 150;     // MIN_PWM stalling onler
  if (is_kicking_l) pwm_l = 255;
  if      (left >  0.05f) { digitalWrite(MOT_L_IN1, LOW);  digitalWrite(MOT_L_IN2, HIGH); }
  else if (left < -0.05f) { digitalWrite(MOT_L_IN1, HIGH); digitalWrite(MOT_L_IN2, LOW);  }
  else                    { digitalWrite(MOT_L_IN1, LOW);  digitalWrite(MOT_L_IN2, LOW); pwm_l = 0; }
  ledcWrite(MOT_L_PWM, pwm_l);

  // Sag motor
  int pwm_r = constrain((int)fabsf(right * 255.0f), 0, 255);
  if (pwm_r > 0 && pwm_r < 150) pwm_r = 150;
  if (is_kicking_r) pwm_r = 255;
  if      (right >  0.05f) { digitalWrite(MOT_R_IN1, HIGH); digitalWrite(MOT_R_IN2, LOW);  }
  else if (right < -0.05f) { digitalWrite(MOT_R_IN1, LOW);  digitalWrite(MOT_R_IN2, HIGH); }
  else                     { digitalWrite(MOT_R_IN1, LOW);  digitalWrite(MOT_R_IN2, LOW); pwm_r = 0; }
  ledcWrite(MOT_R_PWM, pwm_r);
}

// ───────────────────────────────────────────────────────────────────────────
// L0 EMNIYET KATMANI (TFMini < 18cm + ileri komut → motor kes)
// ───────────────────────────────────────────────────────────────────────────
void safety_check() {
  bool moving_forward = (target_linear > 0.05f);
  if (!moving_forward) return;

  static int near_count = 0;
  // Sadece gercek engelleri dikkate al (MIN_RANGE alti kendi govdesi)
  if (global_last_range > MIN_RANGE && global_last_range < SAFETY_HALT_M) near_count++;
  else                                                                      near_count = 0;

  if (near_count >= 3) {
    emergency_latch = true;
    emergency_until = millis() + SAFETY_LATCH_MS;
    drive_off();
  }
}
void safety_release() {
  if (emergency_latch && millis() >= emergency_until) emergency_latch = false;
}

// ───────────────────────────────────────────────────────────────────────────
// CALLBACK'LER
// ───────────────────────────────────────────────────────────────────────────
void cmd_vel_cb(const void *msgin) {
  const auto *m = (const geometry_msgs__msg__Twist *)msgin;
  target_linear  = (float)m->linear.x;
  target_angular = (float)m->angular.z;
  last_cmd_ms    = millis();
}

void scan_enable_cb(const void *msgin) {
  const auto *m = (const std_msgs__msg__Bool *)msgin;
  scan_active = m->data;
  if (!scan_active) {
    scanning_now = false;
    stepper_stop();
  } else {
    // Tarama yeni acildi → mevcut yondan devam et
    scanning_now = true;
    while (tfSerial.available()) tfSerial.read();
    stepper_start();
  }
}

// ───────────────────────────────────────────────────────────────────────────
// /scan, /imu/data_raw, /robot_status YAYINLARI
// ───────────────────────────────────────────────────────────────────────────
void publish_scan() {
  // Bos (raw < MIN) hucreleri komsularla doldur (ufak boslukları interpolate)
  for (int i = 0; i < NUM_SCAN_POINTS; i++) {
    if (raw_ranges[i] >= 0.05f) continue;
    int prev = -1, next = -1;
    for (int j = i - 1; j >= 0; j--)                 if (raw_ranges[j] >= 0.05f) { prev = j; break; }
    for (int j = i + 1; j < NUM_SCAN_POINTS; j++)    if (raw_ranges[j] >= 0.05f) { next = j; break; }
    if (prev != -1 && next != -1) {
      float diff = fabsf(raw_ranges[prev] - raw_ranges[next]);
      if (diff <= INTERPOLATE_TH) {
        float step = (raw_ranges[next] - raw_ranges[prev]) / (next - prev);
        raw_ranges[i] = raw_ranges[prev] + step * (i - prev);
      }
    }
  }

  // Downsample → /scan icin 180 nokta. MIN_RANGE altindaki olcumler robot
  // govdesi/montaj parazit. INFINITY yayinlamak Cartographer'da "no return"
  // = bos isin → engel olarak isaretlenmez. 0 yayinlamak phantom engel
  // yaratir, ASLA YAPMA.
  for (int i = 0; i < PUBLISHED_RES; i++) {
    int src = i * NUM_SCAN_POINTS / PUBLISHED_RES;
    float r = raw_ranges[src];
    pub_ranges[i] = (r < MIN_RANGE) ? INFINITY : r;
  }

  int64_t now_ns = rmw_uros_epoch_nanos();
  scan_msg.header.stamp.sec     = (int32_t)(now_ns / 1000000000LL);
  scan_msg.header.stamp.nanosec = (uint32_t)(now_ns % 1000000000LL);
  scan_msg.header.frame_id.data = (char*)"laser_frame";
  scan_msg.header.frame_id.size = strlen("laser_frame");
  scan_msg.header.frame_id.capacity = scan_msg.header.frame_id.size + 1;

  scan_msg.angle_min       = 0.0;
  scan_msg.angle_increment = (2.0f * (float)M_PI) / PUBLISHED_RES;
  scan_msg.angle_max       = scan_msg.angle_increment * (PUBLISHED_RES - 1);
  scan_msg.range_min       = MIN_RANGE;
  scan_msg.range_max       = MAX_RANGE;
  scan_msg.scan_time       = 0.0;
  scan_msg.time_increment  = 0.0;
  scan_msg.ranges.data     = pub_ranges;
  scan_msg.ranges.size     = PUBLISHED_RES;
  scan_msg.ranges.capacity = PUBLISHED_RES;
  scan_msg.intensities.data = NULL;
  scan_msg.intensities.size = 0;
  scan_msg.intensities.capacity = 0;
  rcl_publish(&scan_pub, &scan_msg, NULL);
}

void publish_imu() {
  int64_t now_ns = rmw_uros_epoch_nanos();
  imu_msg.header.stamp.sec     = (int32_t)(now_ns / 1000000000LL);
  imu_msg.header.stamp.nanosec = (uint32_t)(now_ns % 1000000000LL);
  imu_msg.header.frame_id.data = (char*)"imu_link";
  imu_msg.header.frame_id.size = strlen("imu_link");
  imu_msg.header.frame_id.capacity = imu_msg.header.frame_id.size + 1;

  // MPU6050 montaji: MPU.X yukari (=ROS Z), MPU.Y sol (=ROS Y), MPU.Z geri (=-ROS X)
  imu_msg.linear_acceleration.x = -mpu.getAccZ() * GRAVITY;
  imu_msg.linear_acceleration.y =  mpu.getAccY() * GRAVITY;
  imu_msg.linear_acceleration.z =  mpu.getAccX() * GRAVITY;

  float yaw_dps = mpu.getGyroX();
  if (fabsf(yaw_dps) < 0.03f) yaw_dps = 0.0f;       // deadzone

  imu_msg.angular_velocity.x = -mpu.getGyroZ() * (float)DEG_TO_RAD;
  imu_msg.angular_velocity.y =  mpu.getGyroY() * (float)DEG_TO_RAD;
  imu_msg.angular_velocity.z =  yaw_dps        * (float)DEG_TO_RAD;

  imu_msg.orientation_covariance[0] = -1.0;          // orientation yok
  imu_msg.angular_velocity_covariance[0] = 0.01;
  imu_msg.angular_velocity_covariance[4] = 0.01;
  imu_msg.angular_velocity_covariance[8] = 0.01;
  imu_msg.linear_acceleration_covariance[0] = 0.1;
  imu_msg.linear_acceleration_covariance[4] = 0.1;
  imu_msg.linear_acceleration_covariance[8] = 0.1;
  rcl_publish(&imu_pub, &imu_msg, NULL);
}

void publish_status() {
  // JSON: bagli mi, son mesafe, motor surulduu mu, e_stop latched mi, scan aktif mi
  int n = snprintf(
    status_buf, sizeof(status_buf),
    "{\"agent\":%s,\"range_m\":%.3f,\"motors\":%s,\"estop\":%s,\"scan\":%s,\"rssi\":%d}",
    (agent_state == AG_CONNECTED) ? "true" : "false",
    global_last_range,
    (fabsf(last_left) > 0.01f || fabsf(last_right) > 0.01f) ? "true" : "false",
    emergency_latch ? "true" : "false",
    scan_active ? "true" : "false",
    (int)WiFi.RSSI()
  );
  if (n < 0) n = 0;
  if (n > (int)sizeof(status_buf) - 1) n = sizeof(status_buf) - 1;
  status_buf[n] = '\0';
  status_msg.data.data     = status_buf;
  status_msg.data.size     = n;
  status_msg.data.capacity = sizeof(status_buf);
  rcl_publish(&status_pub, &status_msg, NULL);
}

// ───────────────────────────────────────────────────────────────────────────
// MICRO-ROS ENTITY OLUSTUR / YOK ET
// ───────────────────────────────────────────────────────────────────────────
bool create_entities() {
  allocator = rcl_get_default_allocator();
  rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
  if (rcl_init_options_init(&init_options, allocator) != RCL_RET_OK) return false;
  if (rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator) != RCL_RET_OK) return false;
  if (rclc_node_init_default(&node, "sentrio_v2_esp32", "", &support) != RCL_RET_OK) return false;

  if (rclc_publisher_init_default(&scan_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan), "/scan") != RCL_RET_OK) return false;
  if (rclc_publisher_init_default(&imu_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "/imu/data_raw") != RCL_RET_OK) return false;
  if (rclc_publisher_init_default(&status_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/robot_status") != RCL_RET_OK) return false;

  if (rclc_subscription_init_default(&cmd_vel_sub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "/cmd_vel") != RCL_RET_OK) return false;
  if (rclc_subscription_init_default(&scan_enable_sub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "/scan_enable") != RCL_RET_OK) return false;

  if (rclc_executor_init(&executor, &support.context, 2, &allocator) != RCL_RET_OK) return false;
  rclc_executor_add_subscription(&executor, &cmd_vel_sub,    &cmd_vel_msg,    &cmd_vel_cb,    ON_NEW_DATA);
  rclc_executor_add_subscription(&executor, &scan_enable_sub, &scan_enable_msg, &scan_enable_cb, ON_NEW_DATA);
  return true;
}

void destroy_entities() {
  rcl_subscription_fini(&cmd_vel_sub, &node);
  rcl_subscription_fini(&scan_enable_sub, &node);
  rcl_publisher_fini(&scan_pub, &node);
  rcl_publisher_fini(&imu_pub, &node);
  rcl_publisher_fini(&status_pub, &node);
  rclc_executor_fini(&executor);
  rcl_node_fini(&node);
  rclc_support_fini(&support);
}

void led_blink(int interval_ms) {
  unsigned long now = millis();
  if (now - last_blink_ms >= (unsigned long)interval_ms) {
    led_on = !led_on;
    digitalWrite(ONBOARD_LED, led_on);
    last_blink_ms = now;
  }
}

// ───────────────────────────────────────────────────────────────────────────
// SETUP
// ───────────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n[SENTRIO V2] Firmware baslatiliyor...");

  pinMode(ONBOARD_LED, OUTPUT);
  digitalWrite(ONBOARD_LED, LOW);

  for (int i = 0; i < 4; i++) { pinMode(stepPins[i], OUTPUT); digitalWrite(stepPins[i], LOW); }

  pinMode(MOT_L_IN1, OUTPUT); pinMode(MOT_L_IN2, OUTPUT);
  pinMode(MOT_R_IN1, OUTPUT); pinMode(MOT_R_IN2, OUTPUT);
  pinMode(MOT_STBY,  OUTPUT); digitalWrite(MOT_STBY, HIGH);

  ledcAttach(MOT_L_PWM, 5000, 8);
  ledcAttach(MOT_R_PWM, 5000, 8);
  drive_off();

  Wire.begin(21, 22);
  Wire.setClock(400000);
  mpu.begin();
  Serial.println("[MPU6050] Kalibrasyon (3sn) - robot HAREKETSIZ tutun!");
  delay(2000);
  mpu.calcOffsets();
  delay(300);
  mpu.calcOffsets();
  Serial.printf("[MPU6050] Off Gx=%.3f Gy=%.3f Gz=%.3f\n",
                mpu.getGyroXoffset(), mpu.getGyroYoffset(), mpu.getGyroZoffset());

  tfSerial.begin(115200, SERIAL_8N1, TFMINI_RX, TFMINI_TX);
  delay(80);
  while (tfSerial.available()) tfSerial.read();

  for (int i = 0; i < NUM_SCAN_POINTS; i++) raw_ranges[i] = 0.0f;

  WiFi.mode(WIFI_STA);
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.printf("[WiFi] Baglaniliyor: %s\n", WIFI_SSID);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) { delay(500); Serial.print('.'); }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("[WiFi] IP="); Serial.println(WiFi.localIP());
    set_microros_wifi_transports(WIFI_SSID, WIFI_PASS, AGENT_IP, AGENT_PORT);
    delay(1500);
    agent_state = AG_WAIT;
  } else {
    Serial.println("[WiFi] BAGLANTI BASARISIZ — robot duracak.");
    agent_state = AG_LOST;
  }

  Serial.println("[SENTRIO V2] Setup tamam. Surekli tarama ve cmd_vel bekleniyor.");
}

// ───────────────────────────────────────────────────────────────────────────
// LOOP — adim adim agent state makinesi + sensor poll + tarama islem
// ───────────────────────────────────────────────────────────────────────────
unsigned long pause_until = 0;
bool inter_pause           = false;

void process_scan_steps(unsigned long now) {
  if (!scanning_now || inter_pause) return;
  uint32_t taken = 0;
  portENTER_CRITICAL(&step_mux);
  taken = isr_step_count;
  isr_step_count = 0;
  portEXIT_CRITICAL(&step_mux);
  if (taken == 0) return;

  float r = global_last_range;
  int prev_step = current_step;
  current_step += step_dir * (int)taken;

  int from_idx = constrain((abs(prev_step) * NUM_SCAN_POINTS) / STEPS_PER_REV, 0, NUM_SCAN_POINTS - 1);
  int to_idx   = constrain((abs(current_step) * NUM_SCAN_POINTS) / STEPS_PER_REV, 0, NUM_SCAN_POINTS - 1);
  int lo = min(from_idx, to_idx);
  int hi = max(from_idx, to_idx);
  for (int i = lo; i <= hi; i++) {
    if (r > 0.05f || raw_ranges[i] < 0.05f) raw_ranges[i] = r;
  }

  bool done = (step_dir > 0 && current_step >= STEPS_PER_REV) ||
              (step_dir < 0 && current_step <= 0);
  if (!done) return;

  // Tarama tamamlandi: yayinla, yon ters, kisa pause sonra yeni tur
  stepper_stop();
  if (agent_state == AG_CONNECTED) publish_scan();
  step_dir = -step_dir;
  for (int i = 0; i < NUM_SCAN_POINTS; i++) raw_ranges[i] = 0.0f;
  while (tfSerial.available()) tfSerial.read();
  inter_pause = true;
  pause_until = millis() + INTER_SCAN_MS;
}

void loop() {
  unsigned long now = millis();

  // 1) Sensor pollar (her loop)
  float r = read_tfmini();
  if (r > 0.0f) global_last_range = r;
  mpu.update();

  // 2) cmd_vel watchdog ve emniyet
  if (now - last_cmd_ms > CMD_VEL_TIMEOUT) { target_linear = 0.0f; target_angular = 0.0f; }
  safety_check();
  safety_release();
  set_motors(target_linear, target_angular);

  // 3) Agent state machine
  switch (agent_state) {
    case AG_WAIT: {
      led_blink(500);
      if (rmw_uros_ping_agent(200, 1) == RMW_RET_OK) {
        agent_state = AG_AVAILABLE;
        Serial.println("[ROS] Agent bulundu");
      }
      break;
    }
    case AG_AVAILABLE: {
      led_blink(100);
      if (create_entities()) {
        // Zaman senkron
        for (int i = 0; i < 3; i++) {
          rmw_uros_sync_session(1000);
          if (rmw_uros_epoch_nanos() > 10000000000LL) break;
          delay(10);
        }
        // Tarama init
        current_step = 0;
        step_dir     = +1;
        stepPhase    = 0;
        portENTER_CRITICAL(&step_mux); isr_step_count = 0; portEXIT_CRITICAL(&step_mux);
        for (int i = 0; i < NUM_SCAN_POINTS; i++) raw_ranges[i] = 0.0f;
        while (tfSerial.available()) tfSerial.read();
        scan_active  = true;
        scanning_now = true;
        inter_pause  = false;
        stepper_start();

        agent_state = AG_CONNECTED;
        agent_connected_ms = now;
        digitalWrite(ONBOARD_LED, HIGH);
        Serial.println("[ROS] Bagli, tarama basliyor.");
      } else {
        Serial.println("[ROS] Entity olusturulamadi, tekrar bekleyecek.");
        agent_state = AG_WAIT;
      }
      break;
    }
    case AG_CONNECTED: {
      // Periyodik agent ping
      if (now - agent_connected_ms > 5000) {
        agent_connected_ms = now;
        if (rmw_uros_ping_agent(800, 2) != RMW_RET_OK) {
          Serial.println("[ROS] Agent kaybedildi.");
          stepper_stop();
          destroy_entities();
          drive_off();
          scanning_now = false;
          agent_state = AG_LOST;
          break;
        }
      }
      // IMU 20Hz, status 1Hz
      static unsigned long last_imu = 0, last_status = 0;
      if (now - last_imu >= 50) { last_imu = now; publish_imu(); }
      if (now - last_status >= 1000) { last_status = now; publish_status(); }

      // Tarama isleme + inter-scan pause cikisi
      process_scan_steps(now);
      if (inter_pause && now >= pause_until) {
        inter_pause = false;
        if (scan_active) {
          while (tfSerial.available()) tfSerial.read();
          stepper_start();
        } else {
          scanning_now = false;
        }
      }
      // Aktif tarama bitiyse ve scan_active=true → start
      if (scan_active && !scanning_now && !inter_pause) {
        scanning_now = true;
        stepper_start();
      }
      rclc_executor_spin_some(&executor, RCL_MS_TO_NS(1));
      break;
    }
    case AG_LOST: {
      led_blink(800);
      // Reconnect denemesi 2sn'de bir
      static unsigned long last_try = 0;
      if (now - last_try > 2000) {
        last_try = now;
        if (rmw_uros_ping_agent(200, 1) == RMW_RET_OK) {
          Serial.println("[ROS] Agent geri geldi, baglaniyor...");
          agent_state = AG_WAIT;
        }
      }
      break;
    }
  }
}
