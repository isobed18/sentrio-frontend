#!/usr/bin/env python3
"""
Realistic Scan Throttler — gz lidar'i ESP32 stop-and-go davranisina cevirir
═══════════════════════════════════════════════════════════════════════════
Gercek robotta TFMini Plus tek isin + step motor ile 360 derece tarar:
  • Step motor 333 Hz (half-step), 4096 step/tur
  • Tarama suresi ~12.3 saniye/tur
  • Robot tarama esnasinda durur (stop-and-go); hareket eden iclerinde
    yeni tarama baslayamaz

Sim'de tam 360 lidar 5 Hz'de scan publish ediyor. Bu DOGRULUK acisindan iyi
ama ESP32'nin REALITY'sini test etmiyor (navigator hep taze veri sanip
hareket eder). Bu node:
  • /scan'i (gz tarafindan yayilan) /scan_raw'a remap et
  • Onun yerine /scan'i ESP32 ile ayni hizda (12.3 sn/tur) publish et
  • Bu sirada scan_msg.scan_time / time_increment alanlarini ESP32 gibi
    sifirla, header.stamp guncelle

Boylelikle Cartographer ve navigator gercek robottaki "scan periyodunda
tek seferlik veri" davranisini yasarlar.

Not: Mode realistic_scan:=true verildiginde bu node devreye girer ve gz lidar
ros_gz_bridge'de "scan_raw" topic'ine atanir (bridge.yaml'da remap'li).
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class RealisticScanThrottler(Node):
    SCAN_PERIOD_S = 12.3   # Bir tam pendulum tarama suresi (firmware ile uyumlu)

    def __init__(self):
        super().__init__('realistic_scan_throttler')

        self.declare_parameter('input_topic',  '/scan_raw')
        self.declare_parameter('output_topic', '/scan')
        self.declare_parameter('period_s',     self.SCAN_PERIOD_S)

        self.in_topic  = self.get_parameter('input_topic').get_parameter_value().string_value
        self.out_topic = self.get_parameter('output_topic').get_parameter_value().string_value
        self.period    = float(self.get_parameter('period_s').value)

        self.last_scan = None
        self.last_publish_t = self.get_clock().now()

        self.create_subscription(LaserScan, self.in_topic, self.cb, 10)
        self.pub = self.create_publisher(LaserScan, self.out_topic, 10)
        self.timer = self.create_timer(0.5, self.tick)

        self.get_logger().info(
            f'Realistic scan throttler: {self.in_topic} -> {self.out_topic} '
            f'@ {1.0/self.period:.3f} Hz (~{self.period:.1f} s/tur)'
        )

    def cb(self, msg):
        self.last_scan = msg

    def tick(self):
        now = self.get_clock().now()
        elapsed = (now - self.last_publish_t).nanoseconds / 1e9
        if elapsed < self.period:
            return
        if self.last_scan is None:
            return
        # ESP32 gibi: scan_time + time_increment sifir, header.stamp anlik
        out = LaserScan()
        out.header.stamp = now.to_msg()
        out.header.frame_id = self.last_scan.header.frame_id
        out.angle_min       = self.last_scan.angle_min
        out.angle_max       = self.last_scan.angle_max
        out.angle_increment = self.last_scan.angle_increment
        out.scan_time       = 0.0
        out.time_increment  = 0.0
        out.range_min       = self.last_scan.range_min
        out.range_max       = self.last_scan.range_max
        out.ranges          = list(self.last_scan.ranges)
        out.intensities     = list(self.last_scan.intensities) if self.last_scan.intensities else []
        self.pub.publish(out)
        self.last_publish_t = now


def main(args=None):
    rclpy.init(args=args)
    node = RealisticScanThrottler()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
