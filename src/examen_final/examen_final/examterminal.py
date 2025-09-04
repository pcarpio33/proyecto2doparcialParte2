#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Pure Pursuit + verificación de muros con LiDAR (centraje y freno frontal)
Multivuelta robusta con cronómetro por vuelta y tiempo total.

- Suscribe: /ego_racecar/odom (Odometry), /scan (LaserScan)
- Publica : /drive (AckermannDriveStamped)
- CSV por defecto: thetastar_1.00m_bspline.csv (share/examen_final/resource/ o cwd)
"""

import os, math, csv, time
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped, Point
from ackermann_msgs.msg import AckermannDriveStamped
from visualization_msgs.msg import Marker
from ament_index_python.packages import get_package_share_directory


# ---------------- Utilidades ----------------
def wrap_to_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi

def yaw_from_quat(q):
    s = 2.0 * (q.w * q.z + q.x * q.y)
    c = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(s, c)

def build_pointcloud_from_scan(scan: LaserScan, max_range=25.0, decimate=2):
    idx = np.arange(0, len(scan.ranges), max(1, decimate))
    angles = scan.angle_min + idx * scan.angle_increment
    ranges = np.array(scan.ranges, dtype=np.float32)[idx]
    valid = np.isfinite(ranges)
    ranges = np.clip(ranges[valid], 0.0, max_range)
    angles = angles[valid]
    xs = ranges * np.cos(angles)
    ys = ranges * np.sin(angles)
    return np.vstack([xs, ys]).T  # (N,2)

def resolve_csv_default() -> str:
    try:
        share = get_package_share_directory('examen_final')
        cand = os.path.join(share, 'resource', 'thetastar_1.00m_bspline.csv')
        if os.path.isfile(cand):
            return cand
    except Exception:
        pass
    cand2 = os.path.join(os.getcwd(), 'thetastar_1.00m_bspline.csv')
    if os.path.isfile(cand2):
        return cand2
    return ""

def fmt_time(secs: float) -> str:
    """Devuelve 'mm:ss' dadas unas segundos."""
    m = int(secs // 60)
    s = int(secs % 60)
    return f"{m:02d}:{s:02d}"


# ---------------- Nodo ----------------
class PurePursuitWallSafe(Node):
    def __init__(self):
        super().__init__('dwa_simple_node')  # nombre mantenido

        # Tópicos / archivo
        self.declare_parameter('path_csv', '')
        self.declare_parameter('odom_topic', '/ego_racecar/odom')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('drive_topic', '/drive')

        # Vehículo / límites
        self.declare_parameter('wheelbase', 0.33)
        self.declare_parameter('max_steer', 0.4189)      # ~24°
        self.declare_parameter('speed_base', 3.8)        # m/s base
        self.declare_parameter('a_lat_max', 4.5)         # m/s^2 (curvatura segura)

        # Ruta / lookahead
        self.declare_parameter('pass_radius', 0.9)
        self.declare_parameter('goal_tol', 0.7)
        self.declare_parameter('lookahead', 1.4)

        # LiDAR (anti-pared y freno frontal)
        self.declare_parameter('lidar_range', 25.0)
        self.declare_parameter('scan_decimate', 2)
        self.declare_parameter('front_cone_deg', 12.0)
        self.declare_parameter('front_stop_dist', 0.55)
        self.declare_parameter('front_slow_dist', 1.0)

        self.declare_parameter('wall_sector_deg', 75.0)
        self.declare_parameter('wall_k', 0.22)
        self.declare_parameter('wall_min_clip', 0.15)
        self.declare_parameter('wall_max_bias', 0.28)
        self.declare_parameter('corridor_v1', 0.70)
        self.declare_parameter('corridor_v2', 0.50)

        # Filtros dirección
        self.declare_parameter('max_steer_rate', 1.0)
        self.declare_parameter('steer_lpf_alpha', 0.55)

        # Visual / Loop / Multilap
        self.declare_parameter('viz', True)
        self.declare_parameter('viz_frame', 'map')
        self.declare_parameter('viz_rate', 1.0)
        self.declare_parameter('loop_rate', 20.0)
        self.declare_parameter('laps_total', 10)
        self.declare_parameter('lap_rearm_dist', 2.0)

        # Gestión de reinicio de vuelta
        self.declare_parameter('lap_skip_ahead', 10)     # avanzar N WPs al reiniciar
        self.declare_parameter('lap_grace_time', 1.5)    # s sin freno frontal tras reiniciar

        # ---- Cargar parámetros
        user_csv = self.get_parameter('path_csv').get_parameter_value().string_value
        self.csv_path = user_csv if user_csv else resolve_csv_default()
        if not self.csv_path:
            raise FileNotFoundError("No se encontró thetastar_1.00m_bspline.csv ni en resource/ ni en el cwd.")

        self.odom_topic = self.get_parameter('odom_topic').value
        self.scan_topic = self.get_parameter('scan_topic').value
        self.drive_topic = self.get_parameter('drive_topic').value

        self.L             = float(self.get_parameter('wheelbase').value)
        self.max_steer     = float(self.get_parameter('max_steer').value)
        self.v_base        = float(self.get_parameter('speed_base').value)
        self.a_lat_max     = float(self.get_parameter('a_lat_max').value)

        self.pass_radius   = float(self.get_parameter('pass_radius').value)
        self.goal_tol      = float(self.get_parameter('goal_tol').value)
        self.lookahead     = float(self.get_parameter('lookahead').value)

        self.lidar_range   = float(self.get_parameter('lidar_range').value)
        self.scan_decimate = int(self.get_parameter('scan_decimate').value)
        self.front_cone_deg  = float(self.get_parameter('front_cone_deg').value)
        self.front_stop_dist = float(self.get_parameter('front_stop_dist').value)
        self.front_slow_dist = float(self.get_parameter('front_slow_dist').value)

        self.wall_sector_deg = float(self.get_parameter('wall_sector_deg').value)
        self.wall_k          = float(self.get_parameter('wall_k').value)
        self.wall_min_clip   = float(self.get_parameter('wall_min_clip').value)
        self.wall_max_bias   = float(self.get_parameter('wall_max_bias').value)
        self.corridor_v1     = float(self.get_parameter('corridor_v1').value)
        self.corridor_v2     = float(self.get_parameter('corridor_v2').value)

        self.max_steer_rate  = float(self.get_parameter('max_steer_rate').value)
        self.steer_lpf_alpha = float(self.get_parameter('steer_lpf_alpha').value)

        self.viz       = bool(self.get_parameter('viz').value)
        self.viz_frame = self.get_parameter('viz_frame').get_parameter_value().string_value or 'map'
        self.viz_rate  = float(self.get_parameter('viz_rate').value)

        self.loop_rate_hz = float(self.get_parameter('loop_rate').value)
        self.laps_total   = int(self.get_parameter('laps_total').value)
        self.lap_rearm_d  = float(self.get_parameter('lap_rearm_dist').value)

        self.lap_skip_ahead = int(self.get_parameter('lap_skip_ahead').value)
        self.lap_grace_time = float(self.get_parameter('lap_grace_time').value)

        # ---- Estado
        self.pose = None
        self.scan_base = np.empty((0,2), np.float32)
        self.path = self.load_csv(self.csv_path)
        self.path_idx = 0
        self.initialized_idx = False

        self.last_steer = 0.0
        self.last_steer_filt = 0.0

        # Laps + cronómetro
        self.lap_count = 0
        self.lap_armed = True
        self.grace_until = 0.0  # timestamp hasta el que hay gracia post-vuelta

        self.total_start = time.time()
        self.lap_start   = self.total_start
        self.lap_times   = []  # lista de segundos por vuelta

        # ROS I/O
        qos = QoSProfile(depth=10)
        self.sub_odom = self.create_subscription(Odometry,  self.odom_topic, self.odom_cb, qos)
        self.sub_scan = self.create_subscription(LaserScan, self.scan_topic, self.scan_cb, qos)
        self.pub_drive = self.create_publisher(AckermannDriveStamped, self.drive_topic, qos)

        if self.viz:
            self.pub_wp_marker   = self.create_publisher(Marker, '/dwa/waypoints_marker', 1)
            self.pub_path        = self.create_publisher(Path,   '/dwa/waypoints_path', 1)
            self.pub_wp_current  = self.create_publisher(Marker, '/dwa/wp_current', 1)
            self.pub_target      = self.create_publisher(Marker, '/dwa/target', 1)
            self.create_timer(1.0/max(0.1,self.viz_rate), self.publish_visuals)

        self.timer = self.create_timer(1.0/self.loop_rate_hz, self.control_loop)
        self.get_logger().info(f"[PP+LiDAR] CSV={self.csv_path} pts={len(self.path)}  v_base={self.v_base:.2f} m/s")

    # ---------- I/O ----------
    def load_csv(self, fname):
        pts = []
        with open(fname, 'r') as f:
            rd = csv.DictReader(f)
            for r in rd:
                pts.append((float(r['x']), float(r['y'])))
        if len(pts) < 2:
            self.get_logger().warn("CSV con <2 puntos.")
        self.get_logger().info(f"[PP+LiDAR] Primeros puntos: {pts[:3]}")
        return pts

    def publish_drive(self, v, d):
        msg = AckermannDriveStamped()
        msg.drive.speed = float(v)
        msg.drive.steering_angle = float(d)
        self.pub_drive.publish(msg)
        self.last_steer = float(d)

    # ---------- Callbacks ----------
    def odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.pose = (p.x, p.y, yaw_from_quat(q))
        if not self.initialized_idx and self.path:
            px = np.array([pt[0] for pt in self.path], dtype=np.float32)
            py = np.array([pt[1] for pt in self.path], dtype=np.float32)
            d2 = (px - self.pose[0])**2 + (py - self.pose[1])**2
            self.path_idx = int(np.argmin(d2))
            self.initialized_idx = True
            # arranca cronómetro al “engancharse” a la ruta
            self.total_start = time.time()
            self.lap_start   = self.total_start
            self.get_logger().info(f"[PP+LiDAR] inicio idx={self.path_idx}, wp={self.path[self.path_idx]}")

    def scan_cb(self, msg: LaserScan):
        self.scan_base = build_pointcloud_from_scan(msg, max_range=self.lidar_range, decimate=self.scan_decimate)

    # ---------- Ruta ----------
    def advance_if_reached(self, xy):
        while self.path_idx < len(self.path)-1:
            wp = self.path[self.path_idx]
            if np.hypot(xy[0]-wp[0], xy[1]-wp[1]) <= self.pass_radius:
                self.path_idx += 1
            else:
                break

    def target_point(self, lookahead):
        i = self.path_idx
        last = np.array(self.path[i], dtype=np.float32)
        acc = 0.0
        for j in range(i+1, len(self.path)):
            cur = np.array(self.path[j], dtype=np.float32)
            acc += np.linalg.norm(cur-last); last = cur
            if acc >= lookahead:
                return (float(cur[0]), float(cur[1]))
        return self.path[-1]

    # ---------- LiDAR clearances ----------
    def lidar_clearances(self):
        if self.scan_base.size == 0:
            return 1e9, 1e9, 1e9
        ang = np.arctan2(self.scan_base[:,1], self.scan_base[:,0])
        dist = np.hypot(self.scan_base[:,0], self.scan_base[:,1])

        cone_f = math.radians(self.front_cone_deg)
        m_front = (np.abs(ang) <= cone_f) & (self.scan_base[:,0] > 0.0)
        front_clear = float(np.min(dist[m_front])) if np.any(m_front) else 1e9

        cone_side = math.radians(self.wall_sector_deg)
        m_left  = ((ang >= 0.0) & (ang <= cone_side)) \
                  | ((ang >= math.pi/2 - cone_side) & (ang <= math.pi/2 + cone_side))
        m_right = ((ang <= 0.0) & (ang >= -cone_side)) \
                  | ((ang <= -math.pi/2 + cone_side) & (ang >= -math.pi/2 - cone_side))

        left_clear  = float(np.mean(dist[m_left]))  if np.any(m_left)  else 1e9
        right_clear = float(np.mean(dist[m_right])) if np.any(m_right) else 1e9
        return front_clear, left_clear, right_clear

    def anti_wall_bias(self, left_clear, right_clear):
        lc = max(left_clear,  self.wall_min_clip)
        rc = max(right_clear, self.wall_min_clip)
        wall_err = (1.0/rc) - (1.0/lc)  # + si pared derecha está más cerca -> gira a la izq
        delta_wall = np.clip(self.wall_k * wall_err, -self.wall_max_bias, self.wall_max_bias)
        return float(delta_wall)

    # ---------- Filtro de dirección ----------
    def steer_filter(self, d_raw):
        alpha = self.steer_lpf_alpha
        d_lpf = alpha*d_raw + (1.0-alpha)*self.last_steer_filt
        max_delta = self.max_steer_rate / max(1e-6, self.loop_rate_hz)
        d_rl = float(np.clip(d_lpf, self.last_steer - max_delta, self.last_steer + max_delta))
        self.last_steer_filt = d_rl
        return d_rl

    # ---------- Visual ----------
    def publish_visuals(self):
        if not self.viz or not self.path: return
        now = self.get_clock().now().to_msg()

        mk = Marker()
        mk.header.frame_id = self.viz_frame; mk.header.stamp = now
        mk.ns = "waypoints"; mk.id = 1
        mk.type = Marker.POINTS; mk.action = Marker.ADD
        mk.scale.x = 0.12; mk.scale.y = 0.12
        mk.color.r = 0.1; mk.color.g = 0.8; mk.color.b = 1.0; mk.color.a = 1.0
        mk.points = [Point(x=float(p[0]), y=float(p[1]), z=0.0) for p in self.path]
        self.pub_wp_marker.publish(mk)

        pmsg = Path()
        pmsg.header.frame_id = self.viz_frame; pmsg.header.stamp = now
        for (x,y) in self.path:
            ps = PoseStamped(); ps.header.frame_id = self.viz_frame; ps.header.stamp = now
            ps.pose.position.x = float(x); ps.pose.position.y = float(y); ps.pose.orientation.w = 1.0
            pmsg.poses.append(ps)
        self.pub_path.publish(pmsg)

        if 0 <= self.path_idx < len(self.path):
            wp = self.path[self.path_idx]
            cur = Marker()
            cur.header.frame_id = self.viz_frame; cur.header.stamp = now
            cur.ns = "wp_current"; cur.id = 2
            cur.type = Marker.SPHERE; cur.action = Marker.ADD
            cur.scale.x = cur.scale.y = cur.scale.z = 0.35
            cur.color.r = 1.0; cur.color.g = 1.0; cur.color.b = 0.2; cur.color.a = 0.9
            cur.pose.position.x = float(wp[0]); cur.pose.position.y = float(wp[1]); cur.pose.orientation.w = 1.0
            self.pub_wp_current.publish(cur)

        if hasattr(self, '_last_target_xy'):
            t = self._last_target_xy
            mk2 = Marker()
            mk2.header.frame_id = self.viz_frame; mk2.header.stamp = now
            mk2.ns = "target"; mk2.id = 3
            mk2.type = Marker.SPHERE; mk2.action = Marker.ADD
            mk2.scale.x = mk2.scale.y = mk2.scale.z = 0.30
            mk2.color.r = 1.0; mk2.color.g = 0.2; mk2.color.b = 0.2; mk2.color.a = 0.9
            mk2.pose.position.x = float(t[0]); mk2.pose.position.y = float(t[1]); mk2.pose.orientation.w = 1.0
            self.pub_target.publish(mk2)

    # ---------- Bucle ----------
    def control_loop(self):
        if self.pose is None or not self.path: return

        # Meta + multilap con skip y gracia
        goal = self.path[-1]
        d_goal = np.hypot(self.pose[0]-goal[0], self.pose[1]-goal[1])
        t_now = time.time()

        if not self.lap_armed and d_goal > max(self.lap_rearm_d, 2.0*self.goal_tol):
            self.lap_armed = True

        if d_goal <= self.goal_tol and self.lap_armed:
            # cronómetro de la vuelta
            lap_t = t_now - self.lap_start
            self.lap_times.append(lap_t)
            self.lap_count += 1
            self.lap_armed = False
            self.get_logger().info(f"Vuelta {self.lap_count}/{self.laps_total} completada en {fmt_time(lap_t)}")

            if self.laps_total <= self.lap_count:
                total_t = t_now - self.total_start
                self.publish_drive(0.0, 0.0)
                self.get_logger().info(f"Vueltas completadas: {self.lap_count}")
                self.get_logger().info(f"Tiempo TOTAL: {fmt_time(total_t)}")
                # imprime el detalle de todas las vueltas
                try:
                    for i, lt in enumerate(self.lap_times, 1):
                        self.get_logger().info(f"  - Lap {i}: {fmt_time(lt)}")
                except Exception:
                    pass
                return

            # Reinicio seguro: saltar N puntos desde el inicio
            skip = int(np.clip(self.lap_skip_ahead, 0, max(0, len(self.path)-1)))
            self.path_idx = min(skip, len(self.path)-1)

            # Ventana de gracia: ignorar freno frontal por unos segundos
            self.grace_until = t_now + self.lap_grace_time

            # reinicia cronómetro para la siguiente vuelta
            self.lap_start = t_now
            return

        # Avanza waypoint y target
        self.advance_if_reached((self.pose[0], self.pose[1]))
        target_xy = self.target_point(self.lookahead)
        self._last_target_xy = target_xy

        # Pure Pursuit base
        dx, dy = target_xy[0]-self.pose[0], target_xy[1]-self.pose[1]
        alpha = wrap_to_pi(math.atan2(dy, dx) - self.pose[2])
        Ld = max(0.9, self.lookahead)
        delta_pp = math.atan2(2.0*self.L*math.sin(alpha), Ld)

        # LiDAR: clearances
        front_clear, left_clear, right_clear = self.lidar_clearances()
        delta_wall = self.anti_wall_bias(left_clear, right_clear)

        # Dirección final con filtros
        d_raw = delta_pp + delta_wall
        d_raw = float(np.clip(d_raw, -self.max_steer, self.max_steer))
        d_cmd = self.steer_filter(d_raw)

        # Velocidad base
        v_cmd = self.v_base

        # Freno frontal (desactivado durante gracia)
        if t_now >= self.grace_until:
            if front_clear < self.front_stop_dist:
                v_cmd = 0.0
            elif front_clear < self.front_slow_dist:
                v_cmd = min(v_cmd, 2.0)

        # Reducir por corredor estrecho (si no estamos en gracia)
        if t_now >= self.grace_until:
            min_side = min(left_clear, right_clear)
            if min_side < self.corridor_v2:
                v_cmd = min(v_cmd, 2.2)
            elif min_side < self.corridor_v1:
                v_cmd = min(v_cmd, 3.0)

        # Límite por curvatura
        kappa = abs(math.tan(d_cmd)/max(1e-6, self.L))
        if kappa > 1e-6:
            v_curve = math.sqrt(self.a_lat_max / kappa)
            v_cmd = min(v_cmd, v_curve)

        self.publish_drive(v_cmd, d_cmd)


# ---------------- main ----------------
def main(args=None):
    rclpy.init(args=args)
    node = PurePursuitWallSafe()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
