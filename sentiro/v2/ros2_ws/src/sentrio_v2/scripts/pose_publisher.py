#!/usr/bin/env python3
"""
SENTRIO V2 — Pose Publisher (TANI DESTEKLI)
============================================================================
Cartographer'in `map -> base_footprint` TF'ini 10 Hz'de okur,
geometry_msgs/PoseStamped olarak `/robot_pose` topic'i uzerinden yayar.

TANI: Eger 5 saniyedir TF gelmediyse, TF buffer'da hangi frame'ler oldugunu
loglar -> sorun static TF mi, Cartographer mi, DDS mi belli olur.
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from tf2_ros import (
    Buffer, TransformListener,
    LookupException, ConnectivityException, ExtrapolationException,
)
import time


class PosePublisher(Node):
    PUBLISH_HZ = 10.0
    DIAG_PERIOD = 5.0   # saniye, TF yokken bu kadarda bir tani logu

    def __init__(self):
        super().__init__('sentrio_pose_publisher')
        self.tf_buffer = Buffer()
        # spin_thread=True: TransformListener kendi thread'inde /tf'i
        # tukerir. Aksi halde main thread timer callback'i lookup yaparken
        # /tf abonelik isleyemezsek buffer hep bos kalir (race).
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.pose_pub = self.create_publisher(PoseStamped, '/robot_pose', 10)
        self.diag_pub = self.create_publisher(String, '/pose_diag', 10)
        self.timer = self.create_timer(1.0 / self.PUBLISH_HZ, self.tick)

        self.last_publish_t = 0.0
        self.last_diag_t = time.time()
        self.have_published = False
        self.get_logger().info(
            'Pose publisher hazir. TF map->base_footprint -> /robot_pose @ 10 Hz. '
            'TF yoksa /pose_diag uzerinden tani bilgisi yayinlanir.')

    def tick(self):
        now = time.time()
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        except (LookupException, ConnectivityException, ExtrapolationException) as e:
            # TF yok. 5sn'de bir tani logu
            if now - self.last_diag_t >= self.DIAG_PERIOD:
                self.last_diag_t = now
                self._diagnose(str(e))
            return

        # Basarili lookup
        if not self.have_published:
            self.have_published = True
            self.get_logger().info('✓ TF map->base_footprint geldi! Pose yayini basliyor.')

        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.position.x = t.transform.translation.x
        msg.pose.position.y = t.transform.translation.y
        msg.pose.position.z = 0.0
        msg.pose.orientation = t.transform.rotation
        self.pose_pub.publish(msg)
        self.last_publish_t = now

    def _diagnose(self, err_msg):
        """TF yokken tum bilineni logla -> bug ayiklamayi kolaylastir."""
        # Buffer'da hangi frame'ler var?
        try:
            yaml_str = self.tf_buffer.all_frames_as_yaml()
        except Exception:
            yaml_str = '(buffer dump basarisiz)'

        frames = self._extract_frames(yaml_str)
        diag = {
            'has_map':            'map' in frames,
            'has_odom':           'odom' in frames,
            'has_base_footprint': 'base_footprint' in frames,
            'has_base_link':      'base_link' in frames,
            'has_laser_frame':    'laser_frame' in frames,
            'has_imu_link':       'imu_link' in frames,
            'frame_count':        len(frames),
            'frames':             sorted(frames),
            'last_error':         err_msg.split('\n')[0] if err_msg else '',
        }

        # Insan okunur log
        if not frames:
            self.get_logger().warn(
                '[TANI] TF buffer BOS! /tf hic gelmiyor. '
                'Sebep: DDS calismayabilir veya hicbir TF publisher aktif degil. '
                'Kontrol: ros2 topic echo /tf_static --once')
        elif 'map' not in frames:
            self.get_logger().warn(
                f'[TANI] Static TF\'ler var ({len(frames)} frame) ama "map" YOK. '
                f'Cartographer henuz scan-imu islemedi. '
                f'Sebep: scan/imu cartographer\'a ulasmiyor olabilir.')
        elif 'base_footprint' not in frames:
            self.get_logger().warn(
                f'[TANI] "map" var ama "base_footprint" zincirde degil. '
                f'Frames: {sorted(frames)}')
        else:
            self.get_logger().warn(
                f'[TANI] "map" + "base_footprint" var ama lookup basarisiz: {diag["last_error"]}')

        # Topic'a da yay (UI gostersin)
        import json
        m = String()
        m.data = json.dumps(diag)
        self.diag_pub.publish(m)

    @staticmethod
    def _extract_frames(yaml_str):
        """tf2 yaml'i basit parse — frame adlari satir basinda olur."""
        out = set()
        for line in yaml_str.splitlines():
            line = line.rstrip()
            if not line:
                continue
            # frame satirlari: "frame_name:" formatinda, indentation yok
            if line[0].isalnum() or line[0] in '_-':
                if line.endswith(':'):
                    out.add(line[:-1])
        return out


def main(args=None):
    rclpy.init(args=args)
    node = PosePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
