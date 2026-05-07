#!/usr/bin/env python3
"""
SENTRIO V2 — Kroki Saver
============================================================================
Kullanici UI'da "Kroki Kaydet" butonuna bastiginda /save_kroki tetigi gelir.
Bu node son /map'i 4 formatta dosyaya yazar:

  prefix.pgm   - Standart ROS map_server formati (siyah=engel, beyaz=bos)
  prefix.yaml  - PGM ile birlikte (resolution + origin)
  prefix.png   - Etiketli gorsel (oda boyutlari mm cinsinden, 0.5m grid)
  prefix.json  - Metadata (boyutlar mm, origin, alan, hucre sayilari)

Sonra /kroki_ready uzerinden UI'a {png_path, width_mm, height_mm, area_m2}
mesaji yayinlanir, kullanici dosyaya erisebilir.

Cikti:
  1. ~/sentrio_v2_kroki/        (her zaman)
  2. /mnt/c/.../sentiro/kroki/  (parametre verilirse, Windows tarafina kopya)
"""
import os
import json
import time
import math
import shutil
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String, Empty


class KrokiSaver(Node):
    def __init__(self):
        super().__init__('sentrio_v2_kroki_saver')
        self.declare_parameter('output_dir', os.path.expanduser('~/sentrio_v2_kroki'))
        self.declare_parameter('secondary_dir', '')
        self.output_dir   = self.get_parameter('output_dir').value
        self.secondary_dir = self.get_parameter('secondary_dir').value
        os.makedirs(self.output_dir, exist_ok=True)
        if self.secondary_dir:
            try:
                os.makedirs(self.secondary_dir, exist_ok=True)
            except OSError as e:
                self.get_logger().warn(f'secondary_dir olusmadi ({self.secondary_dir}): {e}')
                self.secondary_dir = ''

        self.last_map = None
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, 10)
        self.create_subscription(Empty, '/save_kroki', self.save_cb, 10)
        self.kroki_pub = self.create_publisher(String, '/kroki_ready', 10)
        self.get_logger().info(f'Kroki saver hazir. Cikti: {self.output_dir}')

    def map_cb(self, msg):
        self.last_map = msg

    def save_cb(self, _msg):
        if self.last_map is None:
            self.get_logger().warn('Henuz harita gelmedi.')
            return
        ts = time.strftime('%Y%m%d_%H%M%S')
        prefix = f'kroki_{ts}'
        self._save(prefix)

    # ─── Asil yazma ────────────────────────────────────────────────────
    def _save(self, prefix):
        msg = self.last_map
        w = msg.info.width
        h = msg.info.height
        res = msg.info.resolution
        ox = msg.info.origin.position.x
        oy = msg.info.origin.position.y
        data = np.array(msg.data, dtype=np.int8).reshape(h, w)

        pgm_path  = os.path.join(self.output_dir, f'{prefix}.pgm')
        yaml_path = os.path.join(self.output_dir, f'{prefix}.yaml')
        png_path  = os.path.join(self.output_dir, f'{prefix}.png')
        json_path = os.path.join(self.output_dir, f'{prefix}.json')

        # PGM
        pgm = np.full((h, w), 205, dtype=np.uint8)
        pgm[data == 0]  = 254
        pgm[data >= 50] = 0
        pgm = np.flipud(pgm)
        with open(pgm_path, 'wb') as f:
            f.write(f'P5\n{w} {h}\n255\n'.encode())
            f.write(pgm.tobytes())

        # YAML
        with open(yaml_path, 'w') as f:
            f.write(
                f"image: {os.path.basename(pgm_path)}\n"
                f"resolution: {res:.6f}\n"
                f"origin: [{ox:.6f}, {oy:.6f}, 0.0]\n"
                "negate: 0\n"
                "occupied_thresh: 0.65\n"
                "free_thresh: 0.196\n"
            )

        # Oda boyutu
        known = data != -1
        if known.any():
            ys, xs = np.where(known)
            min_x_cell, max_x_cell = xs.min(), xs.max()
            min_y_cell, max_y_cell = ys.min(), ys.max()
            width_m  = (max_x_cell - min_x_cell + 1) * res
            height_m = (max_y_cell - min_y_cell + 1) * res
            corner_min = (ox + min_x_cell * res, oy + min_y_cell * res)
            corner_max = (ox + (max_x_cell + 1) * res, oy + (max_y_cell + 1) * res)
        else:
            width_m = height_m = 0.0
            corner_min = corner_max = (0.0, 0.0)

        # PNG
        try:
            self._render_png(png_path, data, w, h, res, ox, oy, width_m, height_m)
        except Exception as e:
            self.get_logger().warn(f'PNG render hatasi: {e}')

        # JSON metadata
        meta = {
            'prefix': prefix,
            'timestamp': time.strftime('%Y-%m-%d %H:%M:%S'),
            'resolution_mm': res * 1000.0,
            'grid_size': {'width': int(w), 'height': int(h)},
            'origin_m': {'x': ox, 'y': oy},
            'room_dimensions': {
                'width_mm':  int(round(width_m * 1000)),
                'height_mm': int(round(height_m * 1000)),
                'area_m2':   width_m * height_m,
            },
            'corners_world_m': {
                'min': {'x': corner_min[0], 'y': corner_min[1]},
                'max': {'x': corner_max[0], 'y': corner_max[1]},
            },
            'cell_counts': {
                'free': int((data == 0).sum()),
                'occupied': int((data >= 50).sum()),
                'unknown': int((data == -1).sum()),
            },
            'files': {'pgm': pgm_path, 'yaml': yaml_path, 'png': png_path},
        }
        with open(json_path, 'w') as f:
            json.dump(meta, f, indent=2, ensure_ascii=False)

        if self.secondary_dir:
            try:
                for src in (pgm_path, yaml_path, png_path, json_path):
                    shutil.copy2(src, self.secondary_dir)
            except Exception as e:
                self.get_logger().warn(f'Ek dizine kopyalanmadi: {e}')

        self.get_logger().info(
            f'[KROKI] {prefix}: {meta["room_dimensions"]["width_mm"]}x'
            f'{meta["room_dimensions"]["height_mm"]} mm, '
            f'{meta["room_dimensions"]["area_m2"]:.3f} m²'
        )

        out = String()
        out.data = json.dumps({
            'png_path':  png_path,
            'yaml_path': yaml_path,
            'json_path': json_path,
            'pgm_path':  pgm_path,
            'width_mm':  meta['room_dimensions']['width_mm'],
            'height_mm': meta['room_dimensions']['height_mm'],
            'area_m2':   round(meta['room_dimensions']['area_m2'], 4),
        })
        self.kroki_pub.publish(out)

    def _render_png(self, path, data, w, h, res, ox, oy, width_m, height_m):
        try:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
            from matplotlib.patches import Rectangle
        except ImportError:
            self.get_logger().warn('matplotlib yok, PNG atlandi.')
            return

        img = np.full((h, w), 0.6)
        img[data == 0]  = 1.0
        img[data >= 50] = 0.0
        img = np.flipud(img)

        x_min, x_max = ox, ox + w * res
        y_min, y_max = oy, oy + h * res

        fig, ax = plt.subplots(figsize=(10, 10))
        ax.imshow(img, cmap='gray', extent=[x_min, x_max, y_min, y_max], origin='lower')

        known = data != -1
        if known.any():
            ys, xs = np.where(known)
            x0 = ox + xs.min() * res
            y0 = oy + ys.min() * res
            box_w = (xs.max() - xs.min() + 1) * res
            box_h = (ys.max() - ys.min() + 1) * res
            ax.add_patch(Rectangle((x0, y0), box_w, box_h,
                                   fill=False, edgecolor='#fb923c',
                                   linewidth=1.5, linestyle='--'))
            mm_w = int(round(box_w * 1000))
            mm_h = int(round(box_h * 1000))
            ax.annotate(f'{mm_w} mm', xy=(x0 + box_w / 2, y0 - 0.05),
                        ha='center', va='top', color='#fb923c', fontsize=12, fontweight='bold')
            ax.annotate(f'{mm_h} mm', xy=(x0 - 0.05, y0 + box_h / 2),
                        ha='right', va='center', color='#fb923c', fontsize=12,
                        fontweight='bold', rotation=90)

        ax.grid(True, color='#3b82f6', alpha=0.3, linestyle=':')
        ax.set_xticks(np.arange(math.floor(x_min * 2) / 2, math.ceil(x_max * 2) / 2, 0.5))
        ax.set_yticks(np.arange(math.floor(y_min * 2) / 2, math.ceil(y_max * 2) / 2, 0.5))
        ax.set_xlabel('X (m)')
        ax.set_ylabel('Y (m)')
        ax.set_title(f'SENTRIO V2 Kroki — {time.strftime("%Y-%m-%d %H:%M:%S")}\n'
                     f'Cozunurluk: {res*1000:.1f} mm/hucre | '
                     f'Oda: {int(round(width_m*1000))}x{int(round(height_m*1000))} mm')
        ax.set_aspect('equal')
        plt.tight_layout()
        plt.savefig(path, dpi=120, bbox_inches='tight')
        plt.close(fig)


def main(args=None):
    rclpy.init(args=args)
    node = KrokiSaver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
