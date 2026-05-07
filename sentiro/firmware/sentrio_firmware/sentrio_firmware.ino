/*
 * SENTRİO Firmware v3 — Data Pump
 * Robot = saf veri pompası. Tüm navigasyon PC tarafında (navigator).
 * Donanım: ESP32 + TFMini Plus + MPU6050 + 28BYJ-48 + TB6612FNG
 * İletişim: micro-ROS over WiFi/UDP
 *
 * Yayınlar: /scan (LaserScan), /imu/data_raw (Imu)
 * Dinler:   /cmd_vel (Twist), /scan_control (Bool)
 * L0 acil durdurma: TFMini < 7cm = robot gövdesi → motorlar kesilir
 * Offline wander YOK, mode FSM YOK.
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

// L0 acil emniyet: robot govdesi ~7cm, altinda motorlar kesilir.
#define SAFETY_HALT_M 0.07f

// ═══════════════════════════════════════════════════════════════════════════════
// GLOBAL NESNELER
// ═══════════════════════════════════════════════════════════════════════════════
HardwareSerial tfSerial(2);
MPU6050 mpu(Wire);

rcl_publisher_t scan_pub, imu_pub;
rcl_subscription_t twist_sub, scan_ctrl_sub;
sensor_msgs__msg__LaserScan scan_msg;
sensor_msgs__msg__Imu imu_msg;
geometry_msgs__msg__Twist twist_msg;
std_msgs__msg__Bool scan_ctrl_msg;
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

// L0 acil durdurma latch'i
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
  bool moving_forward = target_linear > 0.05f;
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

// Wander functions removed

// ═══════════════════════════════════════════════════════════════════════════════
// MOTOR GÜNCELLEME — komut zaman aşımı
// ═══════════════════════════════════════════════════════════════════════════════
void update_motors() {
  unsigned long now = millis();

  if (emergency_latch) {
    drive_motors_off();
    return;
  }

  // Navigator bağlıysa cmd_vel uygulanır. Komut gelmeyeli uzun süre geçtiyse dur.
  if (now - last_cmd_time < 500) {
    set_motors(target_linear, target_angular);
  } else {
    drive_motors_off();
  }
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

// Mod değişimi yok - data pump. Sadece motorları uygula.
void twist_callback(const void *msgin) {
  const geometry_msgs__msg__Twist *msg =
      (const geometry_msgs__msg__Twist *)msgin;
  target_linear = (float)msg->linear.x;
  target_angular = (float)msg->angular.z;
  last_cmd_time = millis();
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
    // Agent yoksa bekle (motorlar kapali)
    drive_motors_off();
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
      scanning_active = true;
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
        
        // Sadece reconnect bekleyecek, motorlar kapali
        drive_motors_off();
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
    // 50ms = 20 Hz IMU — Cartographer extrapolation icin yeterli (UDP loss kompanze)
    if (now - last_imu >= 50) {
      last_imu = now;
      publish_imu();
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

    // Offline mode: ESP32 hicbir sey yapmaz, motorlari kapatip sadece agent bekler
    drive_motors_off();
    stepper_timer_stop();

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
