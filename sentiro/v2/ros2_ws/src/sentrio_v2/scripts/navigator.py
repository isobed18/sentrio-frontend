#!/usr/bin/env python3
"""
SENTRIO V2 — Navigator (A* point-to-point)
============================================================================
Kullanıcı haritada bir noktaya tiklar -> /goal_pose -> A* yol -> robot oraya
gider. Frontier exploration YOK. Otonom dolasma YOK. Sadece kullanici
hedefi varsa hareket eder.

Topics:
  Sub:
    /goal_pose      (PoseStamped)        kullanici hedefi
    /cancel_goal    (Empty)              hedef iptali
    /map            (OccupancyGrid)      Cartographer
    /scan           (LaserScan)          on engel kontrolu
    /robot_pose     (PoseStamped)        pose_publisher (map frame)
    /active_mode    (String, latched)    cmd_vel_mux'tan

  Pub:
    /cmd_vel_auto   (Twist)              cmd_vel_mux'a (sadece AUTO'da gecer)
    /planned_path   (Path)               UI gosterir
    /navigator_state (String, JSON)      UI durum bilgisi

Davranis:
  - Mod AUTO degilken navigator UYUR; cmd_vel uretmez.
  - AUTO + hedef yok -> IDLE
  - AUTO + hedef var -> A* plan -> path follow
  - On engel < 0.30 m -> RECOVERY (geri+don) -> tekrar plan
  - Hedef bilinmeyen alandaysa A* yol bulamaz -> kullaniciya UI'da
    "Hedef bilinmeyen alan, manuel/exploration ile tara" mesaji
"""
import math
import heapq
import json
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, PoseStamped
from std_msgs.msg import String, Empty


def quat_to_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class Navigator(Node):
    # -- Parametreler (mm hassasiyet hedefli) -----------------------------
    OCC_BLOCKED_THR     = 60          # Cartographer occupancy esiği
    ROBOT_RADIUS_CELLS  = 12          # 25 mm/hücre × 12 = 300 mm guvenlik
    GOAL_TOLERANCE      = 0.20        # m, ara waypoint
    FINAL_TOLERANCE     = 0.25        # m, son waypoint (hedef)
    DRIVE_SPEED         = 0.13        # m/s ileri
    TURN_SPEED          = 0.50        # rad/s donus
    MAX_ACCEL_V         = 0.30
    MAX_ACCEL_W         = 1.00
    COLLISION_DIST      = 0.30        # m, bu altinda durdur
    COLLISION_MIN_VALID = 0.20        # m, alti = parazit
    RECOVERY_BACKUP_S   = 1.0
    RECOVERY_TURN_S     = 0.8
    RECOVERY_BACKUP_V   = -0.10
    RECOVERY_TURN_W     = 0.6
    MAX_RECOVERIES      = 2

    def __init__(self):
        super().__init__('sentrio_v2_navigator')

        # Durum
        self.mode             = 'MANUAL'
        self.last_scan        = None
        self.occ              = None
        self.occ_info         = None
        self.have_pose        = False
        self.robot_x          = 0.0
        self.robot_y          = 0.0
        self.robot_yaw        = 0.0
        self.user_goal        = None
        self.current_path     = []
        self.path_idx         = 0
        self.target_v         = 0.0
        self.target_w         = 0.0
        self.current_v        = 0.0
        self.current_w        = 0.0
        self.recovery_phase   = None         # 'backup' | 'turn'
        self.recovery_started = 0.0
        self.recovery_turn_dir = +1
        self.recovery_count   = 0

        latched = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            depth=1,
        )

        self.cmd_pub   = self.create_publisher(Twist,  '/cmd_vel_auto',   10)
        self.path_pub  = self.create_publisher(Path,   '/planned_path',   10)
        self.state_pub = self.create_publisher(String, '/navigator_state', 10)

        self.create_subscription(OccupancyGrid, '/map',         self.map_cb,    10)
        self.create_subscription(LaserScan,     '/scan',        self.scan_cb,   10)
        self.create_subscription(PoseStamped,   '/robot_pose',  self.pose_cb,   20)
        self.create_subscription(PoseStamped,   '/goal_pose',   self.goal_cb,   10)
        self.create_subscription(Empty,         '/cancel_goal', self.cancel_cb, 10)
        self.create_subscription(String,        '/active_mode', self.mode_cb, latched)

        # 10 Hz fsm
        self.timer = self.create_timer(0.1, self.tick)

        self.get_logger().info('Navigator hazir. AUTO modunda /goal_pose bekleniyor.')

    # ─── Callbacks ───────────────────────────────────────────────────────
    def map_cb(self, msg):
        self.occ_info = msg.info
        self.occ = np.array(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)

    def scan_cb(self, msg):
        self.last_scan = msg

    def pose_cb(self, msg):
        self.robot_x = msg.pose.position.x
        self.robot_y = msg.pose.position.y
        self.robot_yaw = quat_to_yaw(msg.pose.orientation)
        self.have_pose = True

    def mode_cb(self, msg):
        new = (msg.data or '').strip().upper()
        if new == self.mode:
            return
        self.get_logger().info(f'[MOD] {self.mode} -> {new}')
        self.mode = new
        # AUTO disina cikinca aktif hareketi sonlandir
        if new != 'AUTO':
            self.target_v = 0.0
            self.target_w = 0.0
            self.recovery_phase = None
            self.cmd_pub.publish(Twist())

    def goal_cb(self, msg):
        gx = msg.pose.position.x
        gy = msg.pose.position.y
        self.user_goal = (gx, gy)
        self.current_path = []
        self.path_idx = 0
        self.recovery_phase = None
        self.recovery_count = 0
        self.publish_path([])
        self.get_logger().info(f'[GOAL] ({gx:.3f}, {gy:.3f}) m')

    def cancel_cb(self, _msg):
        if self.user_goal is None:
            return
        self.get_logger().info('[GOAL] iptal edildi.')
        self.user_goal = None
        self.current_path = []
        self.path_idx = 0
        self.target_v = 0.0
        self.target_w = 0.0
        self.recovery_phase = None
        self.publish_path([])

    # ─── FSM tick ────────────────────────────────────────────────────────
    def tick(self):
        # Durum yayini her zaman (UI canli takip)
        self._publish_state()

        # AUTO disinda cmd_vel_auto sadece 0 (mux zaten suzer ama temiz olalim)
        if self.mode != 'AUTO':
            self.target_v = 0.0
            self.target_w = 0.0
            self._smooth_publish()
            return

        if not self.have_pose:
            self.target_v = 0.0
            self.target_w = 0.0
            self._smooth_publish()
            return

        if self.user_goal is None:
            self.target_v = 0.0
            self.target_w = 0.0
            self._smooth_publish()
            return

        # Recovery oncelikli
        if self.recovery_phase is not None:
            self._do_recovery()
            self._smooth_publish()
            return

        # On engel kontrolu
        if self._collision_ahead():
            self._enter_recovery()
            self._smooth_publish()
            return

        # Path yoksa veya bittiyse plan yap
        if not self.current_path or self.path_idx >= len(self.current_path):
            if self.occ is None:
                self.target_v = 0.0
                self.target_w = 0.0
                self._smooth_publish()
                return
            path = self._plan_astar(self.user_goal)
            if path is None or len(path) < 2:
                # Hedef bilinmeyen / engelli — UI uyari
                self.get_logger().warn('[A*] Yol bulunamadi (hedef bilinmiyor / engelli olabilir).')
                self.user_goal = None
                self.publish_path([])
                self.target_v = 0.0
                self.target_w = 0.0
                self._smooth_publish()
                return
            self.current_path = path
            self.path_idx = 0
            self.publish_path(path)
            self.get_logger().info(f'[A*] {len(path)} waypoint planlandi.')

        # Path takip
        if not self._follow_path():
            # Hedefe ulasildi
            self.get_logger().info('[GOAL] Hedefe ulasildi.')
            self.user_goal = None
            self.current_path = []
            self.path_idx = 0
            self.publish_path([])
            self.target_v = 0.0
            self.target_w = 0.0

        self._smooth_publish()

    # ─── Velocity smoothing (acceleration ramp) ─────────────────────────
    def _smooth_publish(self):
        dt = 0.1
        dv = self.target_v - self.current_v
        dw = self.target_w - self.current_w

        accel_v = self.MAX_ACCEL_V * (0.5 if abs(self.target_v) < abs(self.current_v) else 1.0)
        step_v = accel_v * dt
        step_w = self.MAX_ACCEL_W * dt

        self.current_v = self.current_v + math.copysign(step_v, dv) if abs(dv) > step_v else self.target_v
        self.current_w = self.current_w + math.copysign(step_w, dw) if abs(dw) > step_w else self.target_w

        m = Twist()
        m.linear.x = float(self.current_v)
        m.angular.z = float(self.current_w)
        self.cmd_pub.publish(m)

    # ─── Recovery (engele yapisinca) ────────────────────────────────────
    def _enter_recovery(self):
        self.recovery_count += 1
        if self.recovery_count > self.MAX_RECOVERIES:
            self.get_logger().warn(
                f'[RECOVERY] {self.recovery_count} kez ust uste collision -> hedef IPTAL.')
            self.user_goal = None
            self.current_path = []
            self.path_idx = 0
            self.publish_path([])
            self.recovery_count = 0
            return

        # Engelin saginda mi solunda mi? Ters tarafa don
        turn_dir = +1
        if self.last_scan is not None and len(self.last_scan.ranges) > 0:
            n = len(self.last_scan.ranges)
            qtr = max(1, n // 4)
            left  = [r for r in self.last_scan.ranges[0:qtr]
                     if self.COLLISION_MIN_VALID < r < 5.0]
            right = [r for r in self.last_scan.ranges[n - qtr:n]
                     if self.COLLISION_MIN_VALID < r < 5.0]
            min_l = min(left)  if left  else 5.0
            min_r = min(right) if right else 5.0
            turn_dir = +1 if min_r < min_l else -1

        self.recovery_phase   = 'backup'
        self.recovery_started = time.time()
        self.recovery_turn_dir = turn_dir
        self.current_path = []
        self.path_idx = 0
        self.publish_path([])
        self.get_logger().warn(f'[RECOVERY] backup + turn ({"sol" if turn_dir>0 else "sag"})')

    def _do_recovery(self):
        elapsed = time.time() - self.recovery_started
        if self.recovery_phase == 'backup':
            self.target_v = self.RECOVERY_BACKUP_V
            self.target_w = 0.0
            if elapsed > self.RECOVERY_BACKUP_S:
                self.recovery_phase = 'turn'
                self.recovery_started = time.time()
        elif self.recovery_phase == 'turn':
            self.target_v = 0.0
            self.target_w = self.recovery_turn_dir * self.RECOVERY_TURN_W
            if elapsed > self.RECOVERY_TURN_S:
                self.target_v = 0.0
                self.target_w = 0.0
                self.recovery_phase = None
                # recovery sonrasi dogrudan replan tetiklenir (path bos)

    # ─── On engel kontrolu ──────────────────────────────────────────────
    def _collision_ahead(self):
        if self.last_scan is None or not self.last_scan.ranges:
            return False
        ranges = self.last_scan.ranges
        n = len(ranges)
        # On +-30 derece
        front_end  = max(1, n // 12)
        back_start = n - n // 12
        for i in list(range(0, front_end)) + list(range(back_start, n)):
            r = ranges[i]
            if math.isfinite(r) and self.COLLISION_MIN_VALID < r < self.COLLISION_DIST:
                return True
        return False

    # ─── Path takip (carrot pursuit) ───────────────────────────────────
    def _follow_path(self):
        if not self.current_path:
            return False
        gx, gy = self.current_path[-1]
        if math.hypot(gx - self.robot_x, gy - self.robot_y) < self.FINAL_TOLERANCE:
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
        yaw_err = self._normalize(target_yaw - self.robot_yaw)
        if abs(yaw_err) > 0.4:
            self.target_v = 0.0
            self.target_w = self.TURN_SPEED if yaw_err > 0 else -self.TURN_SPEED
        else:
            self.target_v = self.DRIVE_SPEED
            self.target_w = max(-self.TURN_SPEED, min(self.TURN_SPEED, yaw_err * 1.5))
        return True

    # ─── A* ─────────────────────────────────────────────────────────────
    def _world_to_grid(self, wx, wy):
        if self.occ_info is None:
            return None
        res = self.occ_info.resolution
        ox = self.occ_info.origin.position.x
        oy = self.occ_info.origin.position.y
        return (int((wx - ox) / res), int((wy - oy) / res))

    def _grid_to_world(self, gx, gy):
        res = self.occ_info.resolution
        ox = self.occ_info.origin.position.x
        oy = self.occ_info.origin.position.y
        return (ox + (gx + 0.5) * res, oy + (gy + 0.5) * res)

    def _build_inflated(self):
        grid = self.occ
        obs = grid >= self.OCC_BLOCKED_THR
        unknown = grid == -1
        r = self.ROBOT_RADIUS_CELLS
        inflated = obs.copy()
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if dx * dx + dy * dy > r * r:
                    continue
                shifted = np.roll(np.roll(obs, dy, axis=0), dx, axis=1)
                inflated |= shifted
        # Bilinmeyen alanlari da blocked say -> robot bilinmeyene gormeden girmesin
        inflated |= unknown
        return inflated

    def _plan_astar(self, goal_world):
        if self.occ is None or self.occ_info is None:
            return None
        s = self._world_to_grid(self.robot_x, self.robot_y)
        g = self._world_to_grid(*goal_world)
        h, w = self.occ.shape
        if not (0 <= s[0] < w and 0 <= s[1] < h): return None
        if not (0 <= g[0] < w and 0 <= g[1] < h): return None

        blocked = self._build_inflated()
        sx, sy = s
        if blocked[sy, sx]:
            for dy in range(-2, 3):
                for dx in range(-2, 3):
                    if 0 <= sy + dy < h and 0 <= sx + dx < w:
                        blocked[sy + dy, sx + dx] = False
        gx, gy = g
        if blocked[gy, gx]:
            found = False
            for rr in range(1, 10):
                for dy in range(-rr, rr + 1):
                    for dx in range(-rr, rr + 1):
                        ny, nx = gy + dy, gx + dx
                        if 0 <= ny < h and 0 <= nx < w and not blocked[ny, nx]:
                            g = (nx, ny)
                            found = True
                            break
                    if found: break
                if found: break
            if not found:
                return None

        def heur(a, b):
            return math.hypot(a[0] - b[0], a[1] - b[1])

        open_h = [(0.0, s)]
        came = {}
        gscore = {s: 0.0}
        moves = [(-1,-1,1.414),(-1,0,1.0),(-1,1,1.414),
                 (0,-1,1.0),         (0,1,1.0),
                 (1,-1,1.414), (1,0,1.0), (1,1,1.414)]
        for _ in range(50000):
            if not open_h:
                break
            _, cur = heapq.heappop(open_h)
            if cur == g:
                cells = [cur]
                while cur in came:
                    cur = came[cur]
                    cells.append(cur)
                cells.reverse()
                # Decimate (yumusak yol)
                deci = cells[::3]
                if deci[-1] != cells[-1]:
                    deci.append(cells[-1])
                return [self._grid_to_world(c[0], c[1]) for c in deci]
            for dx, dy, cost in moves:
                nx, ny = cur[0] + dx, cur[1] + dy
                if not (0 <= nx < w and 0 <= ny < h): continue
                if blocked[ny, nx]: continue
                tentative = gscore[cur] + cost
                if (nx, ny) not in gscore or tentative < gscore[(nx, ny)]:
                    gscore[(nx, ny)] = tentative
                    came[(nx, ny)] = cur
                    heapq.heappush(open_h, (tentative + heur((nx, ny), g), (nx, ny)))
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

    def _publish_state(self):
        m = String()
        m.data = json.dumps({
            'mode': self.mode,
            'has_pose': self.have_pose,
            'has_goal': self.user_goal is not None,
            'goal_x': self.user_goal[0] if self.user_goal else None,
            'goal_y': self.user_goal[1] if self.user_goal else None,
            'path_len': len(self.current_path),
            'path_idx': self.path_idx,
            'recovery': self.recovery_phase,
        })
        self.state_pub.publish(m)

    @staticmethod
    def _normalize(a):
        while a > math.pi:  a -= 2 * math.pi
        while a < -math.pi: a += 2 * math.pi
        return a


def main(args=None):
    rclpy.init(args=args)
    node = Navigator()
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
