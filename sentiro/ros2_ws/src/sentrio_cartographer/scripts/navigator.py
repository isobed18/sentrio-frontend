#!/usr/bin/env python3
"""
SENTRIO Navigator — Frontier Keşif + A* Nokta-Nokta Navigasyon
═════════════════════════════════════════════════════════════════
Davranış öncelik sırası:
  1. /goal_pose alındı     → A* ile o noktaya git (STATE_GOAL_DRIVE)
  2. Hedefe ulaşıldı       → STATE_SCANNING (otomatik frontier keşfine dön)
  3. /goal_pose yok        → frontier exploration (SCANNING -> SELECTING -> MOVING)

Pose kaynağı: /odom (sim için ground-truth, gerçek robotta dead reckoning).

Yayınlar:
  /cmd_vel              — DC motor hızı
  /scan_control         — ESP32 tarama on/off (sim'de no-op)
  /navigator_state      — JSON durum (frontend için)
  /planned_path         — nav_msgs/Path, frontend overlay'i için

Aboneler:
  /scan, /map, /imu/data_raw, /odom, /mode, /goal_pose
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid, Path, Odometry
from sensor_msgs.msg import LaserScan, Imu
from geometry_msgs.msg import Twist, PoseStamped, Point
from std_msgs.msg import Bool, String
import numpy as np
import math
import time
import heapq
import json


def quat_to_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class SentrioNavigator(Node):
    STATE_SCANNING           = "SCANNING"
    STATE_WAITING_SCAN       = "WAITING_SCAN"
    STATE_SELECTING_FRONTIER = "SELECTING_FRONTIER"
    STATE_MOVING             = "MOVING"
    STATE_GOAL_DRIVE         = "GOAL_DRIVE"
    STATE_COMPLETE           = "MAPPING_COMPLETE"

    SCAN_DURATION       = 8.0    # frontier modunda tarama bekleme süresi
    COLLISION_DISTANCE  = 0.22   # acil durdurma engel mesafesi (m)
    DRIVE_SPEED         = 0.15
    TURN_SPEED          = 0.5
    GOAL_TOLERANCE      = 0.18   # waypoint'e yaklaşma eşiği (m)
    FINAL_GOAL_TOLERANCE = 0.20  # nihai hedefe yaklaşma (m)
    NO_FRONTIER_STREAK  = 4
    ROBOT_RADIUS_CELLS  = 3      # A* engel inflate (~0.15m @ 0.05res)

    def __init__(self):
        super().__init__('sentrio_navigator')

        # State
        self.state = self.STATE_SCANNING
        self.scan_start_time = None
        self.scan_count = 0
        self.no_frontier_count = 0
        self.current_path = []          # list of (world_x, world_y) waypoints
        self.path_idx = 0
        self.user_goal = None           # (x, y) — set by /goal_pose
        self.last_scan = None
        self.occupancy_grid = None
        self.grid_info = None
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.have_odom = False
        self.mode = "AUTO"

        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            depth=10,
        )

        # Pubs
        self.cmd_pub       = self.create_publisher(Twist,  '/cmd_vel', 10)
        self.scan_ctrl_pub = self.create_publisher(Bool,   '/scan_control', reliable_qos)
        self.state_pub     = self.create_publisher(String, '/navigator_state', 10)
        self.path_pub      = self.create_publisher(Path,   '/planned_path', 10)

        # Subs
        self.create_subscription(LaserScan,    '/scan',        self.scan_cb,  10)
        self.create_subscription(OccupancyGrid,'/map',         self.map_cb,   10)
        self.create_subscription(Imu,          '/imu/data_raw',self.imu_cb,   10)
        self.create_subscription(Odometry,     '/odom',        self.odom_cb,  10)
        self.create_subscription(String,       '/mode',        self.mode_cb,  10)
        self.create_subscription(PoseStamped,  '/goal_pose',   self.goal_cb,  10)

        # Ana döngü 10 Hz
        self.timer = self.create_timer(0.1, self.fsm_loop)

        self.start_scanning()
        self.get_logger().info('SENTRIO Navigator hazir. Mode=AUTO. Hedef icin /goal_pose yayinla.')

    # ═════════════════════════════════════════════════════════════════════
    # Callbacks
    # ═════════════════════════════════════════════════════════════════════
    def scan_cb(self, msg):
        self.last_scan = msg
        if self.state == self.STATE_WAITING_SCAN:
            self.scan_count += 1

    def map_cb(self, msg):
        self.occupancy_grid = np.array(msg.data, dtype=np.int8).reshape(
            (msg.info.height, msg.info.width))
        self.grid_info = msg.info

    def imu_cb(self, msg):
        # /odom yoksa fallback: gyro Z'den yaw integre et (eski davranış)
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
        self.mode = msg.data.strip().upper()
        self.get_logger().info(f'[MOD] {self.mode}')
        if self.mode == "AUTO" and self.state == self.STATE_COMPLETE:
            self.state = self.STATE_SCANNING
            self.no_frontier_count = 0
            self.start_scanning()

    def goal_cb(self, msg):
        gx = msg.pose.position.x
        gy = msg.pose.position.y
        self.user_goal = (gx, gy)
        self.get_logger().info(f'[GOAL] Yeni hedef: ({gx:.2f}, {gy:.2f})')
        # Hedef geldiğinde direkt GOAL_DRIVE'a geç (her durumdan)
        self.stop_scanning()
        self.state = self.STATE_GOAL_DRIVE
        self.current_path = []
        self.path_idx = 0

    # ═════════════════════════════════════════════════════════════════════
    # FSM
    # ═════════════════════════════════════════════════════════════════════
    def fsm_loop(self):
        if self.mode != "AUTO":
            return

        # Durum yayını
        state_msg = String()
        state_msg.data = json.dumps({
            "state": self.state,
            "robot_x": round(self.robot_x, 3),
            "robot_y": round(self.robot_y, 3),
            "robot_yaw": round(self.robot_yaw, 3),
            "scan_count": self.scan_count,
            "no_frontier": self.no_frontier_count,
            "has_goal": self.user_goal is not None,
        })
        self.state_pub.publish(state_msg)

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
        elif self.state == self.STATE_COMPLETE:
            self.stop_robot()

    def _fsm_scanning(self):
        if self.scan_start_time is None:
            self.scan_start_time = time.time()
        if time.time() - self.scan_start_time > self.SCAN_DURATION:
            self.stop_scanning()
            self.state = self.STATE_WAITING_SCAN

    def _fsm_waiting_scan(self):
        if self.occupancy_grid is not None:
            self.state = self.STATE_SELECTING_FRONTIER

    def _fsm_selecting_frontier(self):
        # Eğer kullanıcı hedefi varsa frontier'a hiç gitmiyoruz
        if self.user_goal is not None:
            self.state = self.STATE_GOAL_DRIVE
            return

        frontier = self.find_best_frontier()
        if frontier is None:
            self.no_frontier_count += 1
            if self.no_frontier_count >= self.NO_FRONTIER_STREAK:
                self.state = self.STATE_COMPLETE
                self.get_logger().info('[FSM] Haritalama TAMAMLANDI.')
            else:
                self.state = self.STATE_SCANNING
                self.start_scanning()
            return

        # Frontier'a A* ile yol planla
        path = self.plan_astar(frontier)
        if path is None or len(path) < 2:
            # Yol bulunamadı, biraz daha dolaş
            self.no_frontier_count += 1
            self.state = self.STATE_SCANNING
            self.start_scanning()
            return

        self.current_path = path
        self.path_idx = 0
        self.publish_path(path)
        self.no_frontier_count = 0
        self.state = self.STATE_MOVING
        self.get_logger().info(f'[FSM] Frontier hedefi: ({frontier[0]:.2f},{frontier[1]:.2f}), {len(path)} waypoint')

    def _fsm_moving_to_frontier(self):
        if self.check_collision():
            self.stop_robot()
            self.get_logger().warn('[FSM] Engel — yeniden tara.')
            self.state = self.STATE_SCANNING
            self.start_scanning()
            return

        if not self.follow_path(self.FINAL_GOAL_TOLERANCE):
            return  # path bitti
        # follow_path False döndü → hedefe ulaşıldı
        self.stop_robot()
        self.state = self.STATE_SCANNING
        self.start_scanning()

    def _fsm_goal_drive(self):
        if self.user_goal is None:
            self.state = self.STATE_SCANNING
            self.start_scanning()
            return

        # Engel kontrolü
        if self.check_collision():
            self.stop_robot()
            self.get_logger().warn('[GOAL] Engel — path yeniden planlanacak.')
            self.current_path = []
            self.path_idx = 0
            return

        # Plan yoksa veya path bittiyse, plan yap
        if not self.current_path or self.path_idx >= len(self.current_path):
            if self.occupancy_grid is None:
                return
            path = self.plan_astar(self.user_goal)
            if path is None or len(path) < 2:
                self.get_logger().warn('[GOAL] A* yol bulamadi, scan moduna geciyorum.')
                self.user_goal = None
                self.publish_path([])
                self.state = self.STATE_SCANNING
                self.start_scanning()
                return
            self.current_path = path
            self.path_idx = 0
            self.publish_path(path)
            self.get_logger().info(f'[GOAL] A* path {len(path)} waypoint')

        # Yolda ilerle
        if not self.follow_path(self.FINAL_GOAL_TOLERANCE):
            return  # devam ediyor
        # Hedefe ulaşıldı
        self.stop_robot()
        self.get_logger().info('[GOAL] Hedefe ulasildi.')
        self.user_goal = None
        self.publish_path([])
        # Hedef sonrası tekrar otomatik frontier exploration moduna geç
        self.state = self.STATE_SCANNING
        self.start_scanning()

    # ═════════════════════════════════════════════════════════════════════
    # Path takibi (carrot pursuit)
    # ═════════════════════════════════════════════════════════════════════
    def follow_path(self, final_tolerance):
        """
        path ilerlemiyorsa True (devam ediyor).
        Hedef ulaşılmışsa False döner.
        """
        if not self.current_path:
            return False

        # Önce: nihai noktaya yakınsak bitir
        gx, gy = self.current_path[-1]
        if math.hypot(gx - self.robot_x, gy - self.robot_y) < final_tolerance:
            return False

        # Sonra: mevcut waypoint geçildiyse ileri waypoint seç (carrot)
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

        cmd = Twist()
        if abs(yaw_err) > 0.4:
            cmd.angular.z = self.TURN_SPEED if yaw_err > 0 else -self.TURN_SPEED
            cmd.linear.x = 0.0
        else:
            cmd.linear.x = self.DRIVE_SPEED
            cmd.angular.z = max(-self.TURN_SPEED, min(self.TURN_SPEED, yaw_err * 1.5))
        self.cmd_pub.publish(cmd)
        return True

    # ═════════════════════════════════════════════════════════════════════
    # Tarama Kontrol
    # ═════════════════════════════════════════════════════════════════════
    def start_scanning(self):
        self.scan_start_time = None
        self.scan_count = 0
        msg = Bool(); msg.data = True
        self.scan_ctrl_pub.publish(msg)
        self.stop_robot()

    def stop_scanning(self):
        msg = Bool(); msg.data = False
        self.scan_ctrl_pub.publish(msg)
        self.scan_start_time = None

    def stop_robot(self):
        self.cmd_pub.publish(Twist())

    # ═════════════════════════════════════════════════════════════════════
    # Frontier Tespiti
    # ═════════════════════════════════════════════════════════════════════
    def find_best_frontier(self):
        if self.occupancy_grid is None or self.grid_info is None:
            return None

        grid = self.occupancy_grid
        h, w = grid.shape
        res = self.grid_info.resolution
        ox = self.grid_info.origin.position.x
        oy = self.grid_info.origin.position.y

        frontiers = []
        for y in range(1, h - 1):
            for x in range(1, w - 1):
                if grid[y, x] != 0:
                    continue
                neigh = [grid[y-1,x], grid[y+1,x], grid[y,x-1], grid[y,x+1]]
                if -1 in neigh:
                    wx = ox + (x + 0.5) * res
                    wy = oy + (y + 0.5) * res
                    frontiers.append((wx, wy))

        if not frontiers:
            return None

        clusters = self.cluster_points(frontiers, res * 5)
        valid = [c for c in clusters if len(c) >= 3]
        if not valid:
            return None

        best = None
        best_d = float('inf')
        for cluster in valid:
            cx = sum(p[0] for p in cluster) / len(cluster)
            cy = sum(p[1] for p in cluster) / len(cluster)
            d = math.hypot(cx - self.robot_x, cy - self.robot_y)
            if 0.3 < d < 4.0 and d < best_d:
                best_d = d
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

    # ═════════════════════════════════════════════════════════════════════
    # A* yol planlama
    # ═════════════════════════════════════════════════════════════════════
    def world_to_grid(self, wx, wy):
        if self.grid_info is None:
            return None
        res = self.grid_info.resolution
        ox = self.grid_info.origin.position.x
        oy = self.grid_info.origin.position.y
        gx = int((wx - ox) / res)
        gy = int((wy - oy) / res)
        return gx, gy

    def grid_to_world(self, gx, gy):
        res = self.grid_info.resolution
        ox = self.grid_info.origin.position.x
        oy = self.grid_info.origin.position.y
        return (ox + (gx + 0.5) * res, oy + (gy + 0.5) * res)

    def build_inflated_grid(self):
        """Engelleri robot yarıçapı kadar şişir."""
        grid = self.occupancy_grid.copy()
        h, w = grid.shape
        # Engelli (>50) hücreleri ve sınırı şişir
        obs_mask = grid > 50
        # bilinmeyen (-1) hücreleri de gidilemez kabul et (güvenlik)
        unknown_mask = grid == -1
        blocked = obs_mask | unknown_mask

        r = self.ROBOT_RADIUS_CELLS
        inflated = blocked.copy()
        for dy in range(-r, r+1):
            for dx in range(-r, r+1):
                if dx*dx + dy*dy > r*r:
                    continue
                shifted = np.roll(np.roll(blocked, dy, axis=0), dx, axis=1)
                inflated = inflated | shifted
        return inflated  # True = blocked

    def plan_astar(self, goal_world):
        """A* on inflated grid. Returns world-frame waypoint list or None."""
        if self.occupancy_grid is None or self.grid_info is None:
            return None

        start = self.world_to_grid(self.robot_x, self.robot_y)
        goal  = self.world_to_grid(goal_world[0], goal_world[1])
        h, w = self.occupancy_grid.shape

        if not (0 <= start[0] < w and 0 <= start[1] < h):
            self.get_logger().warn('[A*] Robot harita disinda.')
            return None
        if not (0 <= goal[0] < w and 0 <= goal[1] < h):
            self.get_logger().warn('[A*] Hedef harita disinda.')
            return None

        blocked = self.build_inflated_grid()
        # Eğer start blocked ise: robot kendi pozisyonu engel sayılmamalı.
        # Yakındaki blocked'ı maskle.
        sx, sy = start
        if blocked[sy, sx]:
            for dy in range(-2, 3):
                for dx in range(-2, 3):
                    if 0 <= sy+dy < h and 0 <= sx+dx < w:
                        blocked[sy+dy, sx+dx] = False
        gx, gy = goal
        if blocked[gy, gx]:
            # Hedef yakın komşuda boş bir hücre var mı?
            found = False
            for r in range(1, 6):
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
                self.get_logger().warn('[A*] Hedef engel icinde, alternatif yok.')
                return None

        # 8-connected A*
        def heur(a, b):
            return math.hypot(a[0]-b[0], a[1]-b[1])

        open_heap = []
        heapq.heappush(open_heap, (0.0, start))
        came_from = {}
        gscore = {start: 0.0}
        neighbors = [(-1,-1,1.414),(-1,0,1.0),(-1,1,1.414),
                     (0,-1,1.0),(0,1,1.0),
                     (1,-1,1.414),(1,0,1.0),(1,1,1.414)]
        max_iter = 50000
        it = 0

        while open_heap and it < max_iter:
            it += 1
            _, cur = heapq.heappop(open_heap)
            if cur == goal:
                # Reconstruct
                path_cells = [cur]
                while cur in came_from:
                    cur = came_from[cur]
                    path_cells.append(cur)
                path_cells.reverse()
                # Decimate (her 3 hücrede bir nokta yeterli)
                decimated = path_cells[::3]
                if decimated[-1] != path_cells[-1]:
                    decimated.append(path_cells[-1])
                # World coords
                return [self.grid_to_world(c[0], c[1]) for c in decimated]

            for dx, dy, cost in neighbors:
                nx, ny = cur[0]+dx, cur[1]+dy
                if not (0 <= nx < w and 0 <= ny < h):
                    continue
                if blocked[ny, nx]:
                    continue
                tentative = gscore[cur] + cost
                if (nx, ny) not in gscore or tentative < gscore[(nx, ny)]:
                    gscore[(nx, ny)] = tentative
                    came_from[(nx, ny)] = cur
                    f = tentative + heur((nx, ny), goal)
                    heapq.heappush(open_heap, (f, (nx, ny)))

        self.get_logger().warn(f'[A*] Yol bulunamadi (iter={it}).')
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

    # ═════════════════════════════════════════════════════════════════════
    # Çarpışma kontrolü
    # ═════════════════════════════════════════════════════════════════════
    def check_collision(self):
        if self.last_scan is None:
            return False
        ranges = self.last_scan.ranges
        n = len(ranges)
        if n == 0:
            return False
        # Önü ±30°
        front_end = n // 6
        back_start = n - n // 6
        for i in list(range(0, front_end)) + list(range(back_start, n)):
            r = ranges[i]
            if 0.1 < r < self.COLLISION_DISTANCE:
                return True
        return False

    @staticmethod
    def normalize_angle(a):
        while a > math.pi:  a -= 2*math.pi
        while a < -math.pi: a += 2*math.pi
        return a


def main(args=None):
    rclpy.init(args=args)
    node = SentrioNavigator()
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
