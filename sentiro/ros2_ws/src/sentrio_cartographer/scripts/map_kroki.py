#!/usr/bin/env python3
"""
SENTRIO Map Kroki Generator
═══════════════════════════════════════════════════════════════════
Online mode'da haritalama tamamlandiginda (navigator_state == MAPPING_COMPLETE
veya manuel /save_kroki tetigi) son haritayi 3 formatta kaydeder:

  1. <prefix>.pgm + <prefix>.yaml — Standart ROS map_server formati
  2. <prefix>.png — Boyut etiketleri ve cizgi grid'i ile gorsel kroki
  3. <prefix>.json — Metadata: boyutlar (mm), cozunurluk, oda kose koordinatlari

Yayinlar:
  /kroki_ready (std_msgs/String)  → JSON: {png_path, yaml_path, json_path,
                                            width_mm, height_mm, area_m2}

Aboneler:
  /map (nav_msgs/OccupancyGrid)
  /navigator_state (std_msgs/String)  — STATE_COMPLETE'i izler
  /save_kroki (std_msgs/Empty)        — manuel tetik

Cikti dizini:
  ~/sentrio_kroki/  (ros2 launch ile uretildiginde)
"""
import os
import json
import time
import math
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String, Empty


class MapKroki(Node):
    def __init__(self):
        super().__init__('sentrio_map_kroki')

        # Parametreler — birincil cikti dizini (her zaman) + opsiyonel ek dizin
        self.declare_parameter('output_dir', os.path.expanduser('~/sentrio_kroki'))
        self.declare_parameter('secondary_dir', '')
        self.output_dir = self.get_parameter('output_dir').get_parameter_value().string_value
        self.secondary_dir = self.get_parameter('secondary_dir').get_parameter_value().string_value
        os.makedirs(self.output_dir, exist_ok=True)
        if self.secondary_dir:
            try:
                os.makedirs(self.secondary_dir, exist_ok=True)
            except OSError as e:
                self.get_logger().warn(f'secondary_dir olusturulamadi ({self.secondary_dir}): {e}')
                self.secondary_dir = ''

        # State
        self.last_map = None
        self.last_save_time = 0.0
        self.complete_announced = False

        # Subs
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, 10)
        self.create_subscription(String, '/navigator_state', self.state_cb, 10)
        self.create_subscription(Empty,  '/save_kroki', self.manual_cb, 10)

        # Pub
        self.kroki_pub = self.create_publisher(String, '/kroki_ready', 10)

        self.get_logger().info(f'Map kroki node hazir. Cikti: {self.output_dir}')

    def map_cb(self, msg):
        self.last_map = msg

    def state_cb(self, msg):
        try:
            data = json.loads(msg.data)
            state = data.get('state', '')
            # MAPPING_COMPLETE'a girildiyse ve daha once uretilmediyse uret
            if state == 'MAPPING_COMPLETE' and not self.complete_announced:
                self.complete_announced = True
                self.get_logger().info('[KROKI] Mapping complete tetigi -> kroki uretiliyor')
                self.save_kroki(prefix='final_kroki')
            elif state != 'MAPPING_COMPLETE':
                # COMPLETE'ten cikis halinde tekrar tetiklenebilsin
                self.complete_announced = False
        except Exception:
            pass

    def manual_cb(self, msg):
        self.get_logger().info('[KROKI] Manuel tetik')
        ts = time.strftime('%Y%m%d_%H%M%S')
        self.save_kroki(prefix=f'kroki_{ts}')

    # ─── KROKI URETIMI ──────────────────────────────────────────────────
    def save_kroki(self, prefix='kroki'):
        if self.last_map is None:
            self.get_logger().warn('[KROKI] Henuz harita gelmedi.')
            return

        msg = self.last_map
        w = msg.info.width
        h = msg.info.height
        res = msg.info.resolution
        ox = msg.info.origin.position.x
        oy = msg.info.origin.position.y

        # OccupancyGrid -> numpy
        # data: row-major, (h-1-row)*w + col indeks (Cartographer y eksenini ters yayar)
        # Burada dogrudan kullananiyoruz.
        data = np.array(msg.data, dtype=np.int8).reshape((h, w))

        pgm_path  = os.path.join(self.output_dir, f'{prefix}.pgm')
        yaml_path = os.path.join(self.output_dir, f'{prefix}.yaml')
        png_path  = os.path.join(self.output_dir, f'{prefix}.png')
        json_path = os.path.join(self.output_dir, f'{prefix}.json')

        # ── PGM (standart ROS map_server formati) ──────────────────────
        # 0=engel(siyah), 254=bos(beyaz), 205=bilinmiyor(gri)
        pgm_img = np.full((h, w), 205, dtype=np.uint8)
        pgm_img[data == 0]  = 254
        pgm_img[data >= 50] = 0
        # Y eksenini cevir (PGM y top-down, ROS y bottom-up)
        pgm_img = np.flipud(pgm_img)
        with open(pgm_path, 'wb') as f:
            f.write(f'P5\n{w} {h}\n255\n'.encode())
            f.write(pgm_img.tobytes())

        # ── YAML (PGM ile birlikte) ────────────────────────────────────
        yaml_content = (
            f"image: {os.path.basename(pgm_path)}\n"
            f"resolution: {res:.6f}\n"
            f"origin: [{ox:.6f}, {oy:.6f}, 0.0]\n"
            "negate: 0\n"
            "occupied_thresh: 0.65\n"
            "free_thresh: 0.196\n"
        )
        with open(yaml_path, 'w') as f:
            f.write(yaml_content)

        # ── Oda boyutu (sadece occupied + free hucreler) ───────────────
        known_mask = data != -1
        if known_mask.any():
            ys, xs = np.where(known_mask)
            min_x_cell, max_x_cell = xs.min(), xs.max()
            min_y_cell, max_y_cell = ys.min(), ys.max()
            width_m  = (max_x_cell - min_x_cell + 1) * res
            height_m = (max_y_cell - min_y_cell + 1) * res
            corner_min = (ox + min_x_cell * res, oy + min_y_cell * res)
            corner_max = (ox + (max_x_cell + 1) * res, oy + (max_y_cell + 1) * res)
        else:
            width_m = height_m = 0.0
            corner_min = corner_max = (0.0, 0.0)

        # ── PNG (etiketli, gozle dostu kroki) ──────────────────────────
        # Pure Python — PIL/matplotlib bagimliligi olmadan ppm yaz, sonra
        # matplotlib varsa o kullanilir. Once basit cizimi PPM'de yapip
        # PNG'ye fallback olarak ayni iceriyi yaziyoruz.
        try:
            self._render_png(png_path, data, w, h, res, ox, oy, width_m, height_m)
        except Exception as e:
            self.get_logger().warn(f'PNG render hatasi: {e}')

        # ── JSON metadata ──────────────────────────────────────────────
        meta = {
            'prefix': prefix,
            'timestamp': time.strftime('%Y-%m-%d %H:%M:%S'),
            'resolution_m': float(res),
            'resolution_mm': float(res * 1000.0),
            'grid_size': {'width': int(w), 'height': int(h)},
            'origin_m': {'x': float(ox), 'y': float(oy)},
            'room_dimensions': {
                'width_m': float(width_m),
                'height_m': float(height_m),
                'width_mm': int(round(width_m * 1000)),
                'height_mm': int(round(height_m * 1000)),
                'area_m2': float(width_m * height_m),
            },
            'corners_world_m': {
                'min': {'x': corner_min[0], 'y': corner_min[1]},
                'max': {'x': corner_max[0], 'y': corner_max[1]},
            },
            'files': {
                'pgm': pgm_path,
                'yaml': yaml_path,
                'png': png_path,
            },
            'cell_counts': {
                'free': int(np.sum(data == 0)),
                'occupied': int(np.sum(data >= 50)),
                'unknown': int(np.sum(data == -1)),
            },
        }
        with open(json_path, 'w') as f:
            json.dump(meta, f, indent=2, ensure_ascii=False)

        # Ek dizine kopyala (secondary_dir varsa — proje dizinine de yansir)
        if self.secondary_dir:
            try:
                import shutil
                for src in (pgm_path, yaml_path, png_path, json_path):
                    shutil.copy2(src, self.secondary_dir)
                self.get_logger().info(f'[KROKI] Ek dizine kopyalandi: {self.secondary_dir}')
            except Exception as e:
                self.get_logger().warn(f'Ek dizine kopyalanamadi: {e}')

        self.get_logger().info(
            f"[KROKI] Olusturuldu: {prefix} | "
            f"Oda {meta['room_dimensions']['width_mm']}x{meta['room_dimensions']['height_mm']} mm "
            f"({meta['room_dimensions']['area_m2']:.2f} m²)"
        )

        # /kroki_ready yayin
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
        """Etiketli, gozle dostu kroki PNG."""
        try:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
            from matplotlib.patches import Rectangle
        except ImportError:
            # matplotlib yoksa basit PIL fallback
            self._render_png_pil(path, data, w, h, res, ox, oy, width_m, height_m)
            return

        # Cartographer y'yi ters yayar (h-1-y'de: 0 alttan, h-1 ustten)
        # imshow icin flipud
        img = np.full((h, w), 0.6)            # bilinmeyen — gri
        img[data == 0]  = 1.0                  # bos — beyaz
        img[data >= 50] = 0.0                  # engel — siyah
        img = np.flipud(img)

        fig, ax = plt.subplots(figsize=(10, 10))
        # extent: dunya koordinatlari (m)
        x_min = ox
        x_max = ox + w * res
        y_min = oy
        y_max = oy + h * res
        ax.imshow(img, cmap='gray', extent=[x_min, x_max, y_min, y_max], origin='lower')

        # Bilinen alanin sinirini bul ve kutu ciz
        known_mask = data != -1
        if known_mask.any():
            ys, xs = np.where(known_mask)
            min_x_cell, max_x_cell = xs.min(), xs.max()
            min_y_cell, max_y_cell = ys.min(), ys.max()
            x0 = ox + min_x_cell * res
            y0 = oy + min_y_cell * res
            box_w = (max_x_cell - min_x_cell + 1) * res
            box_h = (max_y_cell - min_y_cell + 1) * res

            ax.add_patch(Rectangle((x0, y0), box_w, box_h, fill=False, edgecolor='#fb923c', linewidth=1.5, linestyle='--'))

            # Boyut etiketleri (mm)
            mm_w = int(round(box_w * 1000))
            mm_h = int(round(box_h * 1000))
            ax.annotate(f'{mm_w} mm', xy=(x0 + box_w/2, y0 - 0.05), ha='center', va='top',
                        color='#fb923c', fontsize=12, fontweight='bold')
            ax.annotate(f'{mm_h} mm', xy=(x0 - 0.05, y0 + box_h/2), ha='right', va='center',
                        color='#fb923c', fontsize=12, fontweight='bold', rotation=90)

        # 0.5m grid
        ax.grid(True, color='#3b82f6', alpha=0.3, linestyle=':')
        ax.set_xticks(np.arange(math.floor(x_min*2)/2, math.ceil(x_max*2)/2, 0.5))
        ax.set_yticks(np.arange(math.floor(y_min*2)/2, math.ceil(y_max*2)/2, 0.5))
        ax.set_xlabel('X (m)')
        ax.set_ylabel('Y (m)')
        ax.set_title(f'SENTRIO Kroki — {time.strftime("%Y-%m-%d %H:%M:%S")}\n'
                     f'Cozunurluk: {res*1000:.1f} mm/hucre | '
                     f'Oda: {int(round(width_m*1000))}x{int(round(height_m*1000))} mm')
        ax.set_aspect('equal')
        plt.tight_layout()
        plt.savefig(path, dpi=120, bbox_inches='tight')
        plt.close(fig)

    def _render_png_pil(self, path, data, w, h, res, ox, oy, width_m, height_m):
        """matplotlib yoksa PIL ile basit gorsel."""
        try:
            from PIL import Image, ImageDraw, ImageFont
        except ImportError:
            self.get_logger().warn('Ne matplotlib ne PIL bulundu, PNG atlandi.')
            return
        # Gri PGM'i RGB'ye cevir
        rgb = np.zeros((h, w, 3), dtype=np.uint8)
        for val in (-1, 0, 100):
            mask = data == val if val != 100 else data >= 50
            if val == -1:    rgb[mask] = (40, 40, 50)
            elif val == 0:   rgb[mask] = (220, 220, 230)
            else:             rgb[mask] = (16, 22, 40)
        rgb = np.flipud(rgb)
        img = Image.fromarray(rgb).resize((w*4, h*4), Image.NEAREST)
        draw = ImageDraw.Draw(img)
        # Boyut etiketi
        try:
            font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 16)
        except Exception:
            font = ImageFont.load_default()
        text = f'Oda: {int(round(width_m*1000))}x{int(round(height_m*1000))} mm | Res: {res*1000:.1f} mm'
        draw.text((10, 10), text, fill=(251, 146, 60), font=font)
        img.save(path)


def main(args=None):
    rclpy.init(args=args)
    node = MapKroki()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
