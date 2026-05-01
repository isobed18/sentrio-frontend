#!/usr/bin/env python3
"""
SENTRIO Offline Wander (PC kopuk simülasyonu)
═══════════════════════════════════════════════════════════════════
Bu düğüm, ESP32 firmware'inde çalışan **L1 offline wander** mantığının
ROS 2 / Gazebo'da bire bir aynı simülasyonudur. Bilgisayar bağlantısı
yokken robotun nasıl davrandığını sim üzerinden gözlemlememizi sağlar.

Davranış (state machine):
  WAIT_SCAN  →  /scan'i topla, 16 sektöre böl, en geniş açık sektörü seç
  TURN       →  hedef sektöre dön
  DRIVE      →  kısa süre düz git
  WAIT_SCAN  ↩  tekrar tara

Yayınlar:
  /cmd_vel              geometry_msgs/Twist
  /robot_mode           std_msgs/String   = "OFFLINE_WANDER" (UI için)
  /wander_state         std_msgs/String   JSON sektör histogramı + seçim
  /navigator_markers    visualization_msgs/MarkerArray  16 sektör + hedef ok

Aboneler:
  /scan
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import String, ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
import math
import time
import json


class OfflineWander(Node):
    # ESP32 firmware'iyle bire bir parametreler
    VFH_NUM_SECTORS         = 16
    VFH_BLOCK_THRESHOLD_M   = 0.45
    WANDER_LINEAR_SPEED     = 0.10
    WANDER_TURN_SPEED       = 0.6
    WANDER_DRIVE_S          = 0.7
    WANDER_TURN_S           = 0.9
    SAFETY_HALT_M           = 0.18

    # Sim'de tarama daha hızlı olduğu için bekleme süresini kısa tut
    SCAN_GATHER_S           = 1.5

    def __init__(self):
        super().__init__('sentrio_offline_wander')

        # Pub
        self.cmd_pub      = self.create_publisher(Twist,       '/cmd_vel', 10)
        self.mode_pub     = self.create_publisher(String,      '/robot_mode', 10)
        self.state_pub    = self.create_publisher(String,      '/wander_state', 10)
        self.markers_pub  = self.create_publisher(MarkerArray, '/navigator_markers', 10)

        # Sub
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)

        # Durum
        self.latest_scan = None
        self.sector_min = [float('inf')] * self.VFH_NUM_SECTORS
        self.best_sector = -1
        self.best_open = 0.0
        self.signed_sec = 0
        self.target_w = 0.0
        self.state = "WAIT_SCAN"
        self.state_start_time = time.time()
        self.emergency_halt = False

        # 20 Hz kontrol döngüsü (firmware ile uyumlu)
        self.timer = self.create_timer(0.05, self.fsm_loop)

        self.get_logger().info('SENTRIO Offline Wander aktif. ESP32 L1 mantigi.')

    def scan_cb(self, msg):
        self.latest_scan = msg

    # ───────────────────────────────────────────────────────────────────
    def fsm_loop(self):
        now = time.time()
        cmd = Twist()

        # /robot_mode yayını (1 Hz yerine her tick — JSON gibi gerçek robotla aynı)
        m = String(); m.data = 'OFFLINE_WANDER'
        self.mode_pub.publish(m)

        # L0 Acil durdurma kontrolü (önde 0.18m'den yakın engel)
        self._update_emergency_halt()
        if self.emergency_halt and self.state == "DRIVE":
            self.get_logger().warn("[L0] Acil durdurma - yakin engel.")
            self.state = "WAIT_SCAN"
            self.state_start_time = now
            cmd.linear.x = 0.0; cmd.angular.z = 0.0
            self.cmd_pub.publish(cmd)
            self._publish_state_json()
            return

        if self.state == "WAIT_SCAN":
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            if now - self.state_start_time > self.SCAN_GATHER_S and self.latest_scan is not None:
                self._compute_vfh_and_kick_off()

        elif self.state == "TURN":
            cmd.linear.x = 0.0
            cmd.angular.z = self.target_w
            if now - self.state_start_time > self.WANDER_TURN_S:
                self.state = "DRIVE"
                self.state_start_time = now
                self.get_logger().info("-> DRIVE")

        elif self.state == "DRIVE":
            cmd.linear.x = self.WANDER_LINEAR_SPEED
            cmd.angular.z = 0.0
            if now - self.state_start_time > self.WANDER_DRIVE_S:
                self.state = "WAIT_SCAN"
                self.state_start_time = now
                self.get_logger().info("-> WAIT_SCAN")

        self.cmd_pub.publish(cmd)
        self._publish_state_json()
        self._publish_markers()

    def _update_emergency_halt(self):
        if self.latest_scan is None:
            self.emergency_halt = False
            return
        n = len(self.latest_scan.ranges)
        if n == 0:
            return
        # ön ±20°
        front_window = max(1, n // 9)
        front_idx = list(range(0, front_window)) + list(range(n - front_window, n))
        nearest = min((self.latest_scan.ranges[i] for i in front_idx if 0.05 < self.latest_scan.ranges[i] < 100), default=10.0)
        self.emergency_halt = nearest < self.SAFETY_HALT_M

    def _compute_vfh_and_kick_off(self):
        ranges = list(self.latest_scan.ranges)
        n = len(ranges)
        if n == 0:
            return

        sector_min = [float('inf')] * self.VFH_NUM_SECTORS
        per = max(1, n // self.VFH_NUM_SECTORS)
        for i, r in enumerate(ranges):
            if r is None or math.isnan(r) or r <= 0.05:
                continue
            sec = min(self.VFH_NUM_SECTORS - 1, i // per)
            if r < sector_min[sec]:
                sector_min[sec] = r
        self.sector_min = sector_min

        # En geniş açık sektörü seç
        best = -1
        best_open = 0.0
        for s in range(self.VFH_NUM_SECTORS):
            if sector_min[s] < self.VFH_BLOCK_THRESHOLD_M:
                continue
            if sector_min[s] > best_open:
                best_open = sector_min[s]
                best = s
        self.best_sector = best
        self.best_open = best_open

        if best < 0:
            # Tamamı engel: 180° dön
            self.target_w = self.WANDER_TURN_SPEED
            self.signed_sec = self.VFH_NUM_SECTORS // 2
            self.get_logger().warn("Tamami engel! 180 don.")
        else:
            signed = best
            if signed >= self.VFH_NUM_SECTORS // 2:
                signed -= self.VFH_NUM_SECTORS
            self.signed_sec = signed
            self.target_w = self.WANDER_TURN_SPEED if signed >= 0 else -self.WANDER_TURN_SPEED
            self.get_logger().info(f"Sektor {best} (ileri={signed}) acikLik={best_open:.2f}m -> TURN")

        self.state = "TURN"
        self.state_start_time = time.time()

    def _publish_state_json(self):
        msg = String()
        msg.data = json.dumps({
            "state": self.state,
            "best_sector": self.best_sector,
            "signed_sec": self.signed_sec,
            "best_open_m": round(self.best_open, 3),
            "sector_min": [round(min(s, 99.0), 3) for s in self.sector_min],
            "emergency": self.emergency_halt,
        })
        self.state_pub.publish(msg)

    def _publish_markers(self):
        """Robot etrafında 16 sektörü renkli pasta dilimi gibi göster + seçilen sektörü ok ile."""
        ma = MarkerArray()

        # Sektör dilimleri (laser_frame'e bağlı)
        for s in range(self.VFH_NUM_SECTORS):
            mr = Marker()
            mr.header.frame_id = 'laser_frame'
            mr.header.stamp = self.get_clock().now().to_msg()
            mr.ns = 'sectors'
            mr.id = s
            mr.type = Marker.LINE_STRIP
            mr.action = Marker.ADD
            mr.scale.x = 0.01
            # Renk: engel = kırmızı, açık = yeşil
            r = self.sector_min[s] if self.sector_min[s] < 99 else self.VFH_BLOCK_THRESHOLD_M * 0.5
            blocked = r < self.VFH_BLOCK_THRESHOLD_M
            if blocked:
                mr.color = ColorRGBA(r=0.95, g=0.2, b=0.2, a=0.8)
            else:
                mr.color = ColorRGBA(r=0.2, g=0.85, b=0.2, a=0.6)
            if s == self.best_sector and not blocked:
                mr.color = ColorRGBA(r=1.0, g=0.85, b=0.0, a=1.0)  # seçilen sarı
                mr.scale.x = 0.025

            angle_start = (s    ) * 2 * math.pi / self.VFH_NUM_SECTORS
            angle_end   = (s + 1) * 2 * math.pi / self.VFH_NUM_SECTORS
            length = min(r, 2.0)
            p0 = Point(x=0.0, y=0.0, z=0.05)
            p1 = Point(x=length * math.cos(angle_start), y=length * math.sin(angle_start), z=0.05)
            p2 = Point(x=length * math.cos(angle_end),   y=length * math.sin(angle_end),   z=0.05)
            mr.points = [p0, p1, p2, p0]
            ma.markers.append(mr)

        # Seçilen sektöre ok
        if self.best_sector >= 0:
            ang = (self.best_sector + 0.5) * 2 * math.pi / self.VFH_NUM_SECTORS
            arr = Marker()
            arr.header.frame_id = 'laser_frame'
            arr.header.stamp = self.get_clock().now().to_msg()
            arr.ns = 'wander_target'
            arr.id = 100
            arr.type = Marker.ARROW
            arr.action = Marker.ADD
            arr.scale.x = 0.30; arr.scale.y = 0.05; arr.scale.z = 0.05
            arr.color = ColorRGBA(r=1.0, g=0.85, b=0.0, a=1.0)
            cy = math.cos(ang * 0.5); sy = math.sin(ang * 0.5)
            arr.pose.orientation.z = sy
            arr.pose.orientation.w = cy
            ma.markers.append(arr)

        self.markers_pub.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = OfflineWander()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
