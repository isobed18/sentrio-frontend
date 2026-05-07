#!/usr/bin/env python3
"""
SENTRIO V2 — Komut Mux (Manuel/Auto Mod)
============================================================================
Tek bir gercegin kaynagi: /cmd_vel'i SADECE bu node yayinlar. Navigator ve
frontend birbirine carpan komutlar yayinlamaz.

Akıs:
  /mode (std_msgs/String)              "MANUAL" | "AUTO" | "ESTOP"
                                       UI tarafından set edilir.
  /cmd_vel_manual (geometry/Twist)     UI WASD komutu (sadece MANUAL'de gecer).
  /cmd_vel_auto   (geometry/Twist)     Navigator komutu (sadece AUTO'da gecer).
  /cmd_vel        (geometry/Twist)     Tek dahili komut → ESP32'ye gider.

Dav:
  - MANUAL: /cmd_vel_manual gecer; /cmd_vel_auto sessizce dusurulur.
  - AUTO:   /cmd_vel_auto gecer; /cmd_vel_manual sessizce dusurulur.
  - ESTOP:  hicbir sey gecmez, ek olarak 50 ms'de bir 0 komut yayinlanir.
  - Komut gelmiyorsa 200 ms'de bir 0 yayinlanir (ESP32 watchdog beslenir).

Bu yapi V1'deki "manuel mod-auto mod karismasi" sorununu donanim/yazilim
acisindan tek noktadan cozer. Navigator AUTO degilken AKTIF SHUTDOWN olur.
"""
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import Twist
from std_msgs.msg import String


class CmdVelMux(Node):
    PUBLISH_HZ      = 20.0
    HEARTBEAT_HZ    = 5.0     # Hicbir komut gelmiyorsa 5 Hz'de 0 yayinla
    CMD_TIMEOUT_S   = 0.5     # Bu kadar suredir komut yoksa 0 yayinla

    def __init__(self):
        super().__init__('sentrio_cmd_vel_mux')

        self.mode = 'MANUAL'   # Default — robot UI olmadan rastgele hareket etmesin
        self._last_manual_t = 0.0
        self._last_auto_t   = 0.0
        self._last_manual_cmd = Twist()
        self._last_auto_cmd   = Twist()

        latched = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            depth=1,
        )

        self.cmd_pub  = self.create_publisher(Twist, '/cmd_vel', 10)
        self.mode_pub = self.create_publisher(String, '/active_mode', latched)

        self.create_subscription(String, '/mode', self.mode_cb, latched)
        self.create_subscription(Twist,  '/cmd_vel_manual', self.manual_cb, 10)
        self.create_subscription(Twist,  '/cmd_vel_auto',   self.auto_cb,   10)

        # Bir kez baslangic modunu yayinla (UI yeni acildiginda gorebilsin)
        self._publish_active_mode()

        self.timer = self.create_timer(1.0 / self.PUBLISH_HZ, self.tick)

        self.get_logger().info(
            'cmd_vel mux hazir. /mode={MANUAL,AUTO,ESTOP}; manuel/auto twist '
            'topic\'leri sadece kendi modunda gecer.')

    # --- Callbacks --------------------------------------------------------
    def mode_cb(self, msg):
        new = (msg.data or '').strip().upper()
        if new not in ('MANUAL', 'AUTO', 'ESTOP'):
            self.get_logger().warn(f'Bilinmeyen mod: "{msg.data}" — yoksayildi.')
            return
        if new != self.mode:
            self.get_logger().info(f'[MOD] {self.mode} → {new}')
            self.mode = new
            self._last_manual_cmd = Twist()
            self._last_auto_cmd   = Twist()
            # ESTOP'a girince hemen 0 yayinla
            if new == 'ESTOP':
                self.cmd_pub.publish(Twist())
        self._publish_active_mode()

    def manual_cb(self, msg):
        self._last_manual_cmd = msg
        self._last_manual_t = time.time()

    def auto_cb(self, msg):
        self._last_auto_cmd = msg
        self._last_auto_t = time.time()

    # --- Tick -------------------------------------------------------------
    def tick(self):
        now = time.time()
        out = Twist()

        if self.mode == 'ESTOP':
            self.cmd_pub.publish(out)
            return

        if self.mode == 'MANUAL':
            if (now - self._last_manual_t) <= self.CMD_TIMEOUT_S:
                out = self._last_manual_cmd
        elif self.mode == 'AUTO':
            if (now - self._last_auto_t) <= self.CMD_TIMEOUT_S:
                out = self._last_auto_cmd

        self.cmd_pub.publish(out)

    def _publish_active_mode(self):
        m = String()
        m.data = self.mode
        self.mode_pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelMux()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Cikiska 0 yayinla
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
