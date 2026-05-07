#!/usr/bin/env python3
"""
SENTRIO Online Navigator (PC Bağlı Mod)
═══════════════════════════════════════════════════════════════════
Bilgisayar bağlıyken çalışan "ağır" otonomi düğümü:
  • Frontier exploration (explore_lite tarzı)
  • A* yol planlama (engellerden inflate'lı occupancy grid üzerinde)
  • İki nokta arası kullanıcı hedefi (/goal_pose -> A*)
  • Yumuşak hız profili (acceleration ramp)

Davranış öncelik sırası:
  1. /goal_pose alındı  → STATE_GOAL_DRIVE (kullanıcı hedefi A*'la)
  2. /goal_pose yok     → frontier exploration (SCANNING -> SELECT -> MOVE)

Pose kaynağı: /odom (sim için ground-truth, gerçek robotta dead reckoning).

Yayınlar:
  /cmd_vel              geometry_msgs/Twist
  /scan_control         std_msgs/Bool             ESP32 tarama tetikleyici
  /navigator_state      std_msgs/String           JSON; UI için
  /planned_path         nav_msgs/Path             Hesaplanan yol
  /navigator_markers    visualization_msgs/MarkerArray  Hedef ve frontier görsel debug

Aboneler:
  /scan, /map, /imu/data_raw, /odom, /mode, /goal_pose
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid, Path, Odometry
from sensor_msgs.msg import LaserScan, Imu
from geometry_msgs.msg import Twist, PoseStamped
from std_msgs.msg import Bool, String, ColorRGBA, Empty
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformListener, LookupException, ConnectivityException, ExtrapolationException
import numpy as np
import math
import time
import heapq
import json


def quat_to_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class OnlineNavigator(Node):
    # State machine
    STATE_SCANNING           = "SCANNING"
    STATE_WAITING_SCAN       = "WAITING_SCAN"
    STATE_SELECTING_FRONTIER = "SELECTING_FRONTIER"
    STATE_MOVING             = "MOVING"
    STATE_GOAL_DRIVE         = "GOAL_DRIVE"
    STATE_RECOVERY           = "RECOVERY"
    STATE_COMPLETE           = "MAPPING_COMPLETE"

    # Hareket parametreleri
    # SCAN_DURATION: ESP32 step motor 1 tam tur ~12.3s + 1.5s pause = 14s.
    # Bu sureden kisa olursa motor tarama tamamlamadan dururuyor → kablo sarilir.
    SCAN_DURATION       = 14.0
    COLLISION_DISTANCE  = 0.30      # 30cm — robot path takip ederken bu sinire ASLA dusmeyecek
    COLLISION_MIN_VALID = 0.20
    DRIVE_SPEED         = 0.13
    TURN_SPEED          = 0.5
    GOAL_TOLERANCE      = 0.20
    FINAL_GOAL_TOLERANCE = 0.30
    NO_FRONTIER_STREAK  = 10
    # KRITIK: A* path planlamasinda inflate (cell sayisi).
    # COLLISION_DISTANCE 0.30m = 12 cell (25mm/cell). A* engele 12 cell uzak
    # yol cizer, robot path takip ederken collision tetiklemez. Boylelikle
    # ileri-geri sonsuz dongu olusmaz.
    ROBOT_RADIUS_CELLS  = 12
    # Frontier secimi icin ayri kucuk inflate — frontier'lar engellere
    # yakin olabilir (kesfedilecek alan tam orada), bu yuzden frontier
    # filtrelemede kucuk marj kullanilir. A* yine GENIS marj ile yol
    # planlar, robot frontier'a guvenle ulaşır.
    FRONTIER_INFLATE_CELLS = 3
    OCCUPANCY_BLOCKED_THR = 60
    MAX_ACCEL_V         = 0.3
    MAX_ACCEL_W         = 1.0
    REPLAN_COOLDOWN_S   = 1.0
    # Collision recovery: engele yapisinca geri git + don
    RECOVERY_BACKUP_S   = 1.0
    RECOVERY_TURN_S     = 0.8
    RECOVERY_BACKUP_V   = -0.10
    RECOVERY_TURN_W     = 0.6
    # Ust uste recovery sayisi — bu sayida tekrar olursa hedef ulasilamaz say
    RECOVERY_MAX_RETRIES = 2

    def __init__(self):
        super().__init__('sentrio_online_navigator')

        # State
        self.state = self.STATE_SCANNING
        self.scan_start_time = None
        self.scan_count = 0
        self.no_frontier_count = 0
        self.current_path = []
        self.path_idx = 0
        self.user_goal = None
        self.last_scan = None
        self.occupancy_grid = None
        self.grid_info = None
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.have_odom = False
        self.mode = "AUTO"
        self._manual_override_until = 0.0  # frontend WASD aktifken navigator cmd_vel gondermez

        # Velocity smoother durum
        self.target_v = 0.0
        self.target_w = 0.0
        self.current_v = 0.0
        self.current_w = 0.0
        # Recovery durum
        self._recovery_phase = None    # "backup" | "turn"
        self._recovery_started = 0.0
        self._recovery_turn_dir = 1    # +1 sol, -1 sag
        self._recovery_return_state = self.STATE_SCANNING
        self._collision_count = 0      # ardisik recovery sayisi (sonsuz dongude takilirsa SCAN'e don)

        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            depth=10,
        )

        # Pubs
        self.cmd_pub       = self.create_publisher(Twist,        '/cmd_vel', 10)
        self.scan_ctrl_pub = self.create_publisher(Bool,         '/scan_control', reliable_qos)
        self.state_pub     = self.create_publisher(String,       '/navigator_state', 10)
        self.path_pub      = self.create_publisher(Path,         '/planned_path', 10)
        self.markers_pub   = self.create_publisher(MarkerArray,  '/navigator_markers', 10)

        # Subs
        self.create_subscription(LaserScan,     '/scan',         self.scan_cb,  10)
        self.create_subscription(OccupancyGrid, '/map',          self.map_cb,   10)
        self.create_subscription(Imu,           '/imu/data_raw', self.imu_cb,   10)
        self.create_subscription(Odometry,      '/odom',         self.odom_cb,  10)
        self.create_subscription(String,        '/robot_mode',   self.mode_cb,  10)
        self.create_subscription(PoseStamped,   '/goal_pose',    self.goal_cb,  10)
        self.create_subscription(Empty,         '/cancel_goal',  self.cancel_goal_cb, 10)
        self.create_subscription(Empty,         '/manual_override', self.manual_override_cb, 10)

        # TF buffer (Cartographer'in map->base_footprint TF'ini izlemek icin)
        # Robot dunya pozunu /odom yerine map frame'den okuyacak
        self.tf_buffer   = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.have_map_tf = False

        # 10 Hz FSM
        self.timer = self.create_timer(0.1, self.fsm_loop)

        self.start_scanning()
        self.get_logger().info('SENTRIO Online Navigator hazir. /goal_pose ile hedef gonderebilirsiniz.')

    # ─── Callbacks ────────────────────────────────────────────────────────
    def scan_cb(self, msg):
        self.last_scan = msg
        if self.state == self.STATE_WAITING_SCAN:
            self.scan_count += 1

    def map_cb(self, msg):
        self.occupancy_grid = np.array(msg.data, dtype=np.int8).reshape(
            (msg.info.height, msg.info.width))
        self.grid_info = msg.info

    def imu_cb(self, msg):
        if self.have_odom:
            return
        now = time.time()
        if not hasattr(self, '_last_imu_t') or self._last_imu_t is None:
            self._last_imu_t = now
            return
        dt = now - self._last_imu_t
        self._last_imu_t = now
        gz = msg.angular_velocity.z
        if abs(gz) > 0.03:
            self.robot_yaw += gz * dt

    def odom_cb(self, msg):
        self.robot_x   = msg.pose.pose.position.x
        self.robot_y   = msg.pose.pose.position.y
        self.robot_yaw = quat_to_yaw(msg.pose.pose.orientation)
        self.have_odom = True

    def mode_cb(self, msg):
        raw = msg.data.strip().upper()
        # ESP32 "AUTONOMOUS" yayinlar, navigator "AUTO" bekler — normalize et
        new_mode = "AUTO" if raw == "AUTONOMOUS" else raw
        # ESP32 MANUAL yayinladiysa AMA navigator aktif hedef/path varsa
        # bu MANUAL navigator'in kendi cmd_vel'inden kaynakli eski bir echo.
        # Navigator kendi modunu degiştirmemeli — firmware tarafinda duzeltildi
        # ama ek guvenlik olarak burada da koru.
        if new_mode == "MANUAL" and (self.user_goal is not None or self.current_path):
            self.get_logger().info(f'[MOD] ESP32 MANUAL echo ignorlandı (aktif hedef/path var)')
            return
        self.mode = new_mode
        self.get_logger().info(f'[MOD] {self.mode}')
        if self.mode == "AUTO" and self.state == self.STATE_COMPLETE:
            self.state = self.STATE_SCANNING
            self.no_frontier_count = 0
            self.start_scanning()

    def goal_cb(self, msg):
        gx = msg.pose.position.x
        gy = msg.pose.position.y
        self.user_goal = (gx, gy)
        self.get_logger().info(f'[GOAL] Yeni hedef: ({gx:.2f}, {gy:.2f}) (eski state/path resetlendi)')
        # KULLANICI HEDEF SECTI -> mode'u AUTO'ya zorla. ESP32 MANUAL'de takilibsa
        # bile navigator'in komut verebilmesi icin gerekli.
        self.mode = "AUTO"
        # YENI HEDEF GELDIGINDE TUM ESKI DURUMU SIFIRLA
        self.stop_scanning()
        self.current_path = []
        self.path_idx = 0
        self.no_frontier_count = 0
        self._last_collision_t = None
        self._complete_started_at = None
        self._collision_count = 0
        self._recovery_phase = None
        self.target_v = 0.0
        self.target_w = 0.0
        self.publish_path([])  # eski yol UI'dan silinsin
        self.state = self.STATE_GOAL_DRIVE

    def cancel_goal_cb(self, msg):
        """Kullanici iptal etti — hedefi sil, scan moduna don."""
        self.get_logger().info('[CANCEL] Hedef iptal edildi.')
        self.user_goal = None
        self.current_path = []
        self.path_idx = 0
        self.no_frontier_count = 0
        self._last_collision_t = None
        self._collision_count = 0
        self._recovery_phase = None
        self.target_v = 0.0
        self.target_w = 0.0
        self.publish_path([])
        self.state = self.STATE_SCANNING
        self.start_scanning()

    def manual_override_cb(self, msg):
        """Frontend WASD aktif — navigator 2 saniye cmd_vel gondermesin.
        Her WASD basilisinda bu tetiklenir, 2sn timeout otomatik biter."""
        self._manual_override_until = time.time() + 2.0
        # Aktif path/hedefi KORU — sadece cmd_vel'i duraklat.
        # Kullanici birakinca navigator kaldigi yerden devam eder.
        self.target_v = 0.0
        self.target_w = 0.0

    # ─── FSM ──────────────────────────────────────────────────────────────
    def _update_pose_from_tf(self):
        """Cartographer'in map->base_footprint TF'inden robot dunya pozunu al.
        TF yoksa cmd_vel + IMU ile dead-reckoning extrapolation."""
        # Once TF dene
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            new_x = t.transform.translation.x
            new_y = t.transform.translation.y
            q = t.transform.rotation
            new_yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
            # TF guncel mi? Aynı pose 3+ saniyedir geliyorsa stale, dead-reckoning kullan
            if (not self.have_map_tf or
                abs(new_x - self.robot_x) > 1e-4 or
                abs(new_y - self.robot_y) > 1e-4 or
                abs(new_yaw - self.robot_yaw) > 1e-3):
                self.robot_x = new_x
                self.robot_y = new_y
                self.robot_yaw = new_yaw
                self._last_tf_update_t = time.time()
            self.have_map_tf = True
            self._tf_pose_x = new_x
            self._tf_pose_y = new_y
            self._tf_pose_yaw = new_yaw
        except (LookupException, ConnectivityException, ExtrapolationException):
            pass

        # DEAD RECKONING: cmd_vel'i integre et — TF cok seyrek (scan rate 0.07Hz)
        # gelmedigi zamanlarda smooth pozisyon takibi
        now = time.time()
        if not hasattr(self, '_dr_last_t') or self._dr_last_t is None:
            self._dr_last_t = now
            return
        dt = now - self._dr_last_t
        self._dr_last_t = now
        if dt > 0.5 or dt <= 0:
            return  # cok uzun ara → guvensiz, atla
        # Cmd_vel'den linear/angular hiz al (suanki uygulanan)
        v = float(self.current_v)
        w = float(self.current_w)
        if abs(v) < 1e-4 and abs(w) < 1e-4:
            return  # robot hareket etmiyor
        # Yaw guncelle, sonra forward direction'da pozisyonu integral et
        self.robot_yaw += w * dt
        self.robot_yaw = self.normalize_angle(self.robot_yaw)
        self.robot_x += v * math.cos(self.robot_yaw) * dt
        self.robot_y += v * math.sin(self.robot_yaw) * dt

    def fsm_loop(self):
        # Robot pozunu MAP frame'den oku + dead-reckoning ile akiciligi sagla
        # ONEMLI: Pose guncelleme DAIMA yapilir (mode ne olursa olsun).
        # Aksi halde manuel modda frontend pozisyon alamaz.
        self._update_pose_from_tf()

        # Durum bilgisini DAIMA yayınla (mode ne olursa olsun).
        # Frontend robot pozisyonunu navigator_state JSON'dan okuyor.
        # Manuel moddayken de pozisyon guncellemesi gerekli.
        state_msg = String()
        state_msg.data = json.dumps({
            "state": self.state,
            "robot_x": round(self.robot_x, 3),
            "robot_y": round(self.robot_y, 3),
            "robot_yaw": round(self.robot_yaw, 3),
            "scan_count": self.scan_count,
            "no_frontier": self.no_frontier_count,
            "has_goal": self.user_goal is not None,
            "path_len": len(self.current_path),
            "mode": self.mode,
        })
        self.state_pub.publish(state_msg)

        if self.mode != "AUTO":
            self.target_v = 0.0
            self.target_w = 0.0
            self._apply_velocity_smoothing()
            self._publish_markers()
            return

        # Frontend WASD aktifse navigator FSM'i duraklat (cmd_vel catismasi onlenir)
        if time.time() < self._manual_override_until:
            self.target_v = 0.0
            self.target_w = 0.0
            self._apply_velocity_smoothing()
            self._publish_markers()
            return

        if self.state == self.STATE_SCANNING:
            self._fsm_scanning()
        elif self.state == self.STATE_WAITING_SCAN:
            self._fsm_waiting_scan()
        elif self.state == self.STATE_SELECTING_FRONTIER:
            self._fsm_selecting_frontier()
        elif self.state == self.STATE_MOVING:
            self._fsm_moving_to_frontier()
        elif self.state == self.STATE_GOAL_DRIVE:
            self._fsm_goal_drive()
        elif self.state == self.STATE_RECOVERY:
            self._fsm_recovery()
        elif self.state == self.STATE_COMPLETE:
            self.target_v = 0.0
            self.target_w = 0.0
            # 30 sn sonra tekrar tara — hocaya net harita verene kadar dene
            if not hasattr(self, '_complete_started_at') or self._complete_started_at is None:
                self._complete_started_at = time.time()
            elif time.time() - self._complete_started_at > 30.0:
                self._complete_started_at = None
                self.no_frontier_count = 0
                self.state = self.STATE_SCANNING
                self.start_scanning()
                self.get_logger().info('[FSM] COMPLETE -> SCANNING (yeniden frontier ara)')

        # Görsel debug ve velocity smoothing
        self._publish_markers()
        self._apply_velocity_smoothing()

    def _apply_velocity_smoothing(self):
        dt = 0.1
        dv = self.target_v - self.current_v
        dw = self.target_w - self.current_w

        is_braking = abs(self.target_v) < abs(self.current_v)
        accel_limit_v = self.MAX_ACCEL_V * 0.5 if is_braking else self.MAX_ACCEL_V

        step_v = accel_limit_v * dt
        step_w = self.MAX_ACCEL_W * dt

        if abs(dv) > step_v:
            self.current_v += math.copysign(step_v, dv)
        else:
            self.current_v = self.target_v

        if abs(dw) > step_w:
            self.current_w += math.copysign(step_w, dw)
        else:
            self.current_w = self.target_w

        # Komut yayını (her 100ms — DiffDrive watchdog için yeterli)
        cmd = Twist()
        cmd.linear.x = float(self.current_v)
        cmd.angular.z = float(self.current_w)
        self.cmd_pub.publish(cmd)

    def _fsm_scanning(self):
        if self.scan_start_time is None:
            self.scan_start_time = time.time()
        # Hızları sıfırla (dur ve tara)
        self.target_v = 0.0
        self.target_w = 0.0
        if time.time() - self.scan_start_time > self.SCAN_DURATION:
            self.stop_scanning()
            self.state = self.STATE_WAITING_SCAN

    def _fsm_waiting_scan(self):
        self.target_v = 0.0
        self.target_w = 0.0
        if self.occupancy_grid is not None:
            self.state = self.STATE_SELECTING_FRONTIER

    def _fsm_selecting_frontier(self):
        if self.user_goal is not None:
            self.state = self.STATE_GOAL_DRIVE
            return

        frontier = self.find_best_frontier()
        if frontier is None:
            self.no_frontier_count += 1
            self.get_logger().warn(f'[FSM] Frontier yok ({self.no_frontier_count}/{self.NO_FRONTIER_STREAK})')
            if self.no_frontier_count >= self.NO_FRONTIER_STREAK:
                self.state = self.STATE_COMPLETE
                self.get_logger().info('[FSM] Haritalama TAMAMLANDI.')
            else:
                self.state = self.STATE_SCANNING
                self.start_scanning()
            return

        path = self.plan_astar(frontier)
        if path is None or len(path) < 2:
            self.no_frontier_count += 1
            self.state = self.STATE_SCANNING
            self.start_scanning()
            return

        self.current_path = path
        self.path_idx = 0
        self.publish_path(path)
        self.no_frontier_count = 0
        self.state = self.STATE_MOVING
        self.get_logger().info(f'[FSM] Frontier ({frontier[0]:.2f},{frontier[1]:.2f}) -> {len(path)} waypoint')

    def _fsm_moving_to_frontier(self):
        if self.check_collision():
            self._trigger_recovery(return_state=self.STATE_SCANNING)
            return

        if not self.follow_path(self.FINAL_GOAL_TOLERANCE):
            self.target_v = 0.0
            self.target_w = 0.0
            self.state = self.STATE_SCANNING
            self.start_scanning()

    def _fsm_goal_drive(self):
        if self.user_goal is None:
            self.state = self.STATE_SCANNING
            self.start_scanning()
            return

        # Robot pozisyonu henuz alinmadiysa bekle (TF veya odom gelmeli)
        if not self.have_map_tf and not self.have_odom:
            self.get_logger().warn('[GOAL] Robot pozu yok (TF/odom bekleniyor)...', throttle_duration_sec=3.0)
            return

        # Collision olduysa RECOVERY state'ine gec — robot geri gitsin + donsun.
        # GOAL_DRIVE'da kalip target_v=0 yapmak fiziksel hareketsizlige yol acar.
        if self.check_collision():
            self._trigger_recovery(return_state=self.STATE_GOAL_DRIVE)
            return

        if not self.current_path or self.path_idx >= len(self.current_path):
            if self.occupancy_grid is None:
                return
            path = self.plan_astar(self.user_goal)
            if path is None or len(path) < 2:
                # Hedef bilinmeyen alanda olabilir — hedefe en yakin frontier'a
                # gidip oradan kesfetmeye basla. user_goal korunur, harita
                # buyudukce sonraki replan'da gercek yol bulunur.
                frontier = self.find_best_frontier()
                if frontier is not None:
                    path = self.plan_astar(frontier)
                    if path is not None and len(path) >= 2:
                        self.current_path = path
                        self.path_idx = 0
                        self.publish_path(path)
                        self.get_logger().info(
                            f'[GOAL] Hedef bilinmiyor -> en yakin frontier '
                            f'({frontier[0]:.2f},{frontier[1]:.2f}) ile kesfet')
                        return
                self.get_logger().warn('[GOAL] A* + frontier yok — biraz tara.')
                self.publish_path([])
                self.state = self.STATE_SCANNING
                self.start_scanning()
                return
            self.current_path = path
            self.path_idx = 0
            self.publish_path(path)
            self.get_logger().info(f'[GOAL] A* {len(path)} waypoint')

        if not self.follow_path(self.FINAL_GOAL_TOLERANCE):
            self.target_v = 0.0
            self.target_w = 0.0
            self.get_logger().info('[GOAL] Hedefe ulasildi.')
            self.user_goal = None
            self.publish_path([])
            self.state = self.STATE_SCANNING
            self.start_scanning()

    # ─── Recovery (engel yapisinca geri git + don) ────────────────────────
    def _trigger_recovery(self, return_state):
        """Engel yapisinca cagrilir — robot geri gitsin sonra donsun, sonra
        return_state'e dussun. Path silinir, replan tetiklenir."""
        self._collision_count += 1
        # Ust uste cok recovery gerektiyse hedef ULASILMAZ — iptal et,
        # kullanici farkli hedef secebilir (kullanici UI'da "Hedef ulasilamaz"
        # log goruyor ve farkli yer secebiliyor).
        if self._collision_count > self.RECOVERY_MAX_RETRIES:
            self.get_logger().warn(
                f'[RECOVERY] {self._collision_count} kez ust uste collision -> '
                f'HEDEF ULASILAMAZ, iptal.')
            self._collision_count = 0
            self.user_goal = None    # bu hedef ulasilamaz, iptal et
            self.publish_path([])
            self.current_path = []
            self.path_idx = 0
            self.target_v = 0.0
            self.target_w = 0.0
            self.state = self.STATE_SCANNING
            self.start_scanning()
            return

        # Engelin saginda mi solunda mi? Lidar'in sol yarisi mi sag yarisi mi
        # daha yakin engel? Tersine don.
        turn_dir = +1  # default sol
        if self.last_scan is not None and len(self.last_scan.ranges) > 0:
            n = len(self.last_scan.ranges)
            qtr = n // 4
            # Sol = bin [0..qtr], Sag = bin [n-qtr..n]
            valids_left  = [r for r in self.last_scan.ranges[0:qtr]
                            if self.COLLISION_MIN_VALID < r < 5.0]
            valids_right = [r for r in self.last_scan.ranges[n-qtr:n]
                            if self.COLLISION_MIN_VALID < r < 5.0]
            min_left  = min(valids_left)  if valids_left  else 5.0
            min_right = min(valids_right) if valids_right else 5.0
            # Daha yakin engel hangi tarafsa, ZIT yone don
            turn_dir = +1 if min_right < min_left else -1

        self._recovery_phase = "backup"
        self._recovery_started = time.time()
        self._recovery_turn_dir = turn_dir
        # Recovery sonrasi HER ZAMAN SCAN'a don — yeni harita olusur, A* yeni
        # yol bulur. Eger user_goal varsa fsm_selecting_frontier zaten
        # GOAL_DRIVE'a geri donduurur. Bu sayede ileri-geri sonsuz dongu
        # kirilir cunku scan sirasinda Cartographer yeni engel kenarlarini isler.
        self._recovery_return_state = self.STATE_SCANNING
        self.current_path = []
        self.path_idx = 0
        self.publish_path([])
        self.get_logger().warn(
            f'[RECOVERY {self._collision_count}/{self.RECOVERY_MAX_RETRIES}] '
            f'Engel yapisik -> backup {self.RECOVERY_BACKUP_S}s + '
            f'turn {("sol" if turn_dir>0 else "sag")} {self.RECOVERY_TURN_S}s '
            f'-> SCAN'
        )
        self.state = self.STATE_RECOVERY

    def _fsm_recovery(self):
        elapsed = time.time() - self._recovery_started
        if self._recovery_phase == "backup":
            self.target_v = self.RECOVERY_BACKUP_V
            self.target_w = 0.0
            if elapsed > self.RECOVERY_BACKUP_S:
                self._recovery_phase = "turn"
                self._recovery_started = time.time()
        elif self._recovery_phase == "turn":
            self.target_v = 0.0
            self.target_w = self._recovery_turn_dir * self.RECOVERY_TURN_W
            if elapsed > self.RECOVERY_TURN_S:
                self.target_v = 0.0
                self.target_w = 0.0
                self._recovery_phase = None
                # Ardisik recovery sayaci hareket ettikten sonra azalt
                self._collision_count = max(0, self._collision_count - 1)
                self.state = self._recovery_return_state
                if self.state == self.STATE_SCANNING:
                    self.start_scanning()

    # ─── Path takibi ──────────────────────────────────────────────────────
    def follow_path(self, final_tolerance):
        if not self.current_path:
            return False

        gx, gy = self.current_path[-1]
        if math.hypot(gx - self.robot_x, gy - self.robot_y) < final_tolerance:
            return False

        while self.path_idx < len(self.current_path) - 1:
            wx, wy = self.current_path[self.path_idx]
            if math.hypot(wx - self.robot_x, wy - self.robot_y) < self.GOAL_TOLERANCE:
                self.path_idx += 1
            else:
                break

        wx, wy = self.current_path[self.path_idx]
        dx = wx - self.robot_x
        dy = wy - self.robot_y
        target_yaw = math.atan2(dy, dx)
        yaw_err = self.normalize_angle(target_yaw - self.robot_yaw)

        if abs(yaw_err) > 0.4:
            self.target_v = 0.0
            self.target_w = self.TURN_SPEED if yaw_err > 0 else -self.TURN_SPEED
        else:
            self.target_v = self.DRIVE_SPEED
            self.target_w = max(-self.TURN_SPEED, min(self.TURN_SPEED, yaw_err * 1.5))
        return True

    # ─── Tarama kontrol ──────────────────────────────────────────────────
    def start_scanning(self):
        self.scan_start_time = None
        self.scan_count = 0
        msg = Bool(); msg.data = True
        self.scan_ctrl_pub.publish(msg)
        self.target_v = 0.0
        self.target_w = 0.0

    def stop_scanning(self):
        msg = Bool(); msg.data = False
        self.scan_ctrl_pub.publish(msg)
        self.scan_start_time = None

    # ─── Frontier ────────────────────────────────────────────────────────
    def find_best_frontier(self):
        if self.occupancy_grid is None or self.grid_info is None:
            return None

        grid = self.occupancy_grid
        h, w = grid.shape
        res = self.grid_info.resolution
        ox = self.grid_info.origin.position.x
        oy = self.grid_info.origin.position.y
        # Frontier filtrelemede KUCUK inflate (FRONTIER_INFLATE_CELLS).
        # Cunku frontier'lar engele yakin olabilir (kesf edilecek bolge orasi);
        # buyuk inflate frontier'lari yok eder. Robot frontier'a A* ile gider,
        # A* GENIS inflate kullanir → guvenli surus.
        obs_mask = grid >= self.OCCUPANCY_BLOCKED_THR
        r = self.FRONTIER_INFLATE_CELLS
        obs_inflated = obs_mask.copy()
        for dy in range(-r, r+1):
            for dx in range(-r, r+1):
                if dx*dx + dy*dy > r*r:
                    continue
                shifted = np.roll(np.roll(obs_mask, dy, axis=0), dx, axis=1)
                obs_inflated |= shifted

        frontiers = []
        # Cartographer occupancy: -1=unknown, 0..60=free-ish, >=60=blocked
        # SADECE grid==0 cok katidir, kismen gozlenmis 1-59 hucreleri free say
        for y in range(1, h - 1):
            for x in range(1, w - 1):
                v = grid[y, x]
                if v < 0 or v >= self.OCCUPANCY_BLOCKED_THR or obs_inflated[y, x]:
                    continue
                neigh = [grid[y-1,x], grid[y+1,x], grid[y,x-1], grid[y,x+1]]
                if -1 in neigh:
                    wx = ox + (x + 0.5) * res
                    wy = oy + (y + 0.5) * res
                    frontiers.append((wx, wy))

        if not frontiers:
            return None

        # Daha sik kume — kucuk frontier'lari da yakala (eski 3 yerine 2)
        clusters = self.cluster_points(frontiers, res * 4)
        valid = [c for c in clusters if len(c) >= 2]
        if not valid:
            return None

        # explore_lite skor: cluster_buyuklugu / (mesafe + 1.0) — yakindaki buyuk
        # frontier'lari tercih et. Mesafe penalty cok agresif olmasin.
        best = None
        best_score = -1.0
        # Mesafe filtresi: cok yakin (kendi govdesi) veya cok uzak (haritadan disari)
        # 15m'ye kadar tut — kucuk haritalarda da frontier bulunsun
        for cluster in valid:
            cx = sum(p[0] for p in cluster) / len(cluster)
            cy = sum(p[1] for p in cluster) / len(cluster)
            d = math.hypot(cx - self.robot_x, cy - self.robot_y)
            if d < 0.20 or d > 15.0:
                continue
            score = len(cluster) / (d + 1.0)
            if score > best_score:
                best_score = score
                best = (cx, cy)
        # Hicbir cluster eslesmediyse en yakin valid cluster'i ver (fallback)
        if best is None and valid:
            min_d = float('inf')
            for cluster in valid:
                cx = sum(p[0] for p in cluster) / len(cluster)
                cy = sum(p[1] for p in cluster) / len(cluster)
                d = math.hypot(cx - self.robot_x, cy - self.robot_y)
                if d < min_d and d > 0.20:
                    min_d = d
                    best = (cx, cy)
        return best

    def cluster_points(self, points, threshold):
        if not points:
            return []
        visited = [False] * len(points)
        clusters = []
        for i in range(len(points)):
            if visited[i]:
                continue
            cluster = [points[i]]
            visited[i] = True
            queue = [i]
            while queue:
                idx = queue.pop(0)
                for j in range(len(points)):
                    if visited[j]:
                        continue
                    if math.hypot(points[idx][0]-points[j][0], points[idx][1]-points[j][1]) < threshold:
                        visited[j] = True
                        cluster.append(points[j])
                        queue.append(j)
            clusters.append(cluster)
        return clusters

    # ─── A* ──────────────────────────────────────────────────────────────
    def world_to_grid(self, wx, wy):
        if self.grid_info is None:
            return None
        res = self.grid_info.resolution
        ox = self.grid_info.origin.position.x
        oy = self.grid_info.origin.position.y
        return (int((wx - ox) / res), int((wy - oy) / res))

    def grid_to_world(self, gx, gy):
        res = self.grid_info.resolution
        ox = self.grid_info.origin.position.x
        oy = self.grid_info.origin.position.y
        return (ox + (gx + 0.5) * res, oy + (gy + 0.5) * res)

    def build_inflated_grid(self):
        """Bilinen engelleri robot yaricapi kadar sisir + bilinmeyen (-1)
        hucreleri BLOCKED say. Robot bilmedigi alana gormeden GIRMESIN
        (engele dalmamasi icin).

        Kullanici tikladigi hedef bilinmeyendeyse: A* yol bulamaz ->
        navigator scan moduna doner, frontier exploration baslar, harita
        buyur, sonraki replan'da hedef bilinen olur, gercek yol bulunur.
        Boylece "explore-as-you-go" davranisi otomatik."""
        grid = self.occupancy_grid
        obs_mask = grid >= self.OCCUPANCY_BLOCKED_THR
        unknown_mask = grid == -1
        r = self.ROBOT_RADIUS_CELLS
        # Engelleri inflate et
        inflated = obs_mask.copy()
        for dy in range(-r, r+1):
            for dx in range(-r, r+1):
                if dx*dx + dy*dy > r*r:
                    continue
                shifted = np.roll(np.roll(obs_mask, dy, axis=0), dx, axis=1)
                inflated |= shifted
        # Bilinmeyen hucreleri de blocked say (robot bilinene gitsin)
        inflated |= unknown_mask
        return inflated

    def plan_astar(self, goal_world):
        if self.occupancy_grid is None or self.grid_info is None:
            return None
        start = self.world_to_grid(self.robot_x, self.robot_y)
        goal  = self.world_to_grid(goal_world[0], goal_world[1])
        h, w = self.occupancy_grid.shape

        if not (0 <= start[0] < w and 0 <= start[1] < h): return None
        if not (0 <= goal[0]  < w and 0 <= goal[1]  < h): return None

        blocked = self.build_inflated_grid()
        sx, sy = start
        if blocked[sy, sx]:
            for dy in range(-2, 3):
                for dx in range(-2, 3):
                    if 0 <= sy+dy < h and 0 <= sx+dx < w:
                        blocked[sy+dy, sx+dx] = False
        gx, gy = goal
        if blocked[gy, gx]:
            found = False
            for r in range(1, 10):
                for dy in range(-r, r+1):
                    for dx in range(-r, r+1):
                        ny, nx = gy+dy, gx+dx
                        if 0 <= ny < h and 0 <= nx < w and not blocked[ny, nx]:
                            goal = (nx, ny)
                            found = True
                            break
                    if found: break
                if found: break
            if not found:
                return None

        def heur(a, b):
            return math.hypot(a[0]-b[0], a[1]-b[1])

        open_heap = [(0.0, start)]
        came_from = {}
        gscore = {start: 0.0}
        neighbors = [(-1,-1,1.414),(-1,0,1.0),(-1,1,1.414),
                     (0,-1,1.0),(0,1,1.0),
                     (1,-1,1.414),(1,0,1.0),(1,1,1.414)]
        max_iter = 50000

        for _ in range(max_iter):
            if not open_heap: break
            _, cur = heapq.heappop(open_heap)
            if cur == goal:
                cells = [cur]
                while cur in came_from:
                    cur = came_from[cur]
                    cells.append(cur)
                cells.reverse()
                decimated = cells[::3]
                if decimated[-1] != cells[-1]:
                    decimated.append(cells[-1])
                return [self.grid_to_world(c[0], c[1]) for c in decimated]
            for dx, dy, cost in neighbors:
                nx, ny = cur[0]+dx, cur[1]+dy
                if not (0 <= nx < w and 0 <= ny < h): continue
                if blocked[ny, nx]: continue
                tentative = gscore[cur] + cost
                if (nx, ny) not in gscore or tentative < gscore[(nx, ny)]:
                    gscore[(nx, ny)] = tentative
                    came_from[(nx, ny)] = cur
                    heapq.heappush(open_heap, (tentative + heur((nx, ny), goal), (nx, ny)))
        return None

    def publish_path(self, path):
        msg = Path()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        for wx, wy in path:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = float(wx)
            ps.pose.position.y = float(wy)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.path_pub.publish(msg)

    # ─── Marker görsel debug ─────────────────────────────────────────────
    def _publish_markers(self):
        ma = MarkerArray()
        # Hedef gösterimi (kullanıcı goal veya frontier)
        if self.user_goal is not None or (self.current_path and self.state in (self.STATE_MOVING, self.STATE_SELECTING_FRONTIER)):
            target = self.user_goal if self.user_goal else (self.current_path[-1] if self.current_path else None)
            if target:
                m = Marker()
                m.header.frame_id = 'map'
                m.header.stamp = self.get_clock().now().to_msg()
                m.ns = 'goal'
                m.id = 0
                m.type = Marker.SPHERE
                m.action = Marker.ADD
                m.pose.position.x = float(target[0])
                m.pose.position.y = float(target[1])
                m.pose.position.z = 0.05
                m.pose.orientation.w = 1.0
                m.scale.x = 0.2; m.scale.y = 0.2; m.scale.z = 0.2
                m.color = ColorRGBA(r=1.0, g=0.85, b=0.0, a=1.0)
                ma.markers.append(m)

        # Robot pozisyonu (mavi ok)
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'robot'
        m.id = 1
        m.type = Marker.ARROW
        m.action = Marker.ADD
        m.pose.position.x = self.robot_x
        m.pose.position.y = self.robot_y
        m.pose.position.z = 0.05
        # yaw -> quaternion
        cy = math.cos(self.robot_yaw * 0.5)
        sy = math.sin(self.robot_yaw * 0.5)
        m.pose.orientation.z = sy
        m.pose.orientation.w = cy
        m.scale.x = 0.25; m.scale.y = 0.05; m.scale.z = 0.05
        m.color = ColorRGBA(r=0.2, g=0.5, b=1.0, a=1.0)
        ma.markers.append(m)

        self.markers_pub.publish(ma)

    # ─── Çarpışma ────────────────────────────────────────────────────────
    def check_collision(self):
        if self.last_scan is None:
            return False
        ranges = self.last_scan.ranges
        n = len(ranges)
        if n == 0:
            return False
        # Sadece ön ±30° (n/12 her tarafta)
        front_end = max(1, n // 12)
        back_start = n - n // 12
        # COLLISION_MIN_VALID altindaki okumalar = robot kendi govdesi / sensor paraziti
        for i in list(range(0, front_end)) + list(range(back_start, n)):
            r = ranges[i]
            if self.COLLISION_MIN_VALID < r < self.COLLISION_DISTANCE:
                return True
        return False

    @staticmethod
    def normalize_angle(a):
        while a > math.pi:  a -= 2*math.pi
        while a < -math.pi: a += 2*math.pi
        return a


def main(args=None):
    rclpy.init(args=args)
    node = OnlineNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        ctrl = Bool(); ctrl.data = False
        node.scan_ctrl_pub.publish(ctrl)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
