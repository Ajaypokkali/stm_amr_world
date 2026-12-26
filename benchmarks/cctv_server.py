#!/usr/bin/env python3
import heapq
import math
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Image
from tf2_ros import TransformBroadcaster


# Exact camera poses matching world_corridor_crowd.sdf: (x, y, z, pitch, yaw)
CAMERAS = {
    'cctv_sw':      (-1.8,  0.0, 4.2, 0.58,  0.0),
    'cctv_smid':    (16.0,  0.0, 4.5, 0.65,  math.pi),
    'cctv_se':      (29.5,  0.0, 4.2, 0.55,  math.pi),
    'cctv_central': (15.0, 18.8, 4.2, 0.55, -math.pi / 2.0),
    'cctv_west':    ( 1.0, 18.8, 4.2, 0.55, -math.pi / 2.0),
    'cctv_north':   (-1.8, 16.0, 4.2, 0.55,  0.0),
}
IMG_W, IMG_H = 640, 480
HFOV = 1.45
FOCAL = IMG_W / (2.0 * math.tan(HFOV / 2.0))
BEACON_Z = 0.325
BARRICADE_Z = 0.50

# Corridor network intersections (6 junctions around Block A & Block B)
NODES = {
    'SW': ( 1.0,  0.0),
    'SC': (15.0,  0.0),
    'SE': (27.0,  0.0),
    'NW': ( 1.0, 16.0),
    'NC': (15.0, 16.0),
    'NE': (27.0, 16.0),
}

# Undirected corridor segments: (node_a, node_b, corridor_label)
SEGMENTS = [
    ('SW', 'SC', 'SOUTH_W'),
    ('SC', 'SE', 'SOUTH_E'),
    ('SW', 'NW', 'WEST'),
    ('SC', 'NC', 'CENTRAL'),
    ('SE', 'NE', 'EAST'),
    ('NW', 'NC', 'NORTH_W'),
    ('NC', 'NE', 'NORTH_E'),
]

# Building footprints (inflated 0.8 m) for direct line-of-sight checks
BUILDINGS = [
    (4.0 - 0.22, 12.0 + 0.22, 3.0 - 0.22, 13.0 + 0.22),
    (18.0 - 0.22, 24.0 + 0.22, 3.0 - 0.22, 13.0 + 0.22),
]


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def point_to_segment_dist(px, py, ax, ay, bx, by) -> float:
    dx, dy = bx - ax, by - ay
    l2 = dx * dx + dy * dy
    if l2 < 1e-9:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / l2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def segment_hits_box(p1, p2, box) -> bool:
    xmin, xmax, ymin, ymax = box
    x1, y1 = p1
    x2, y2 = p2
    dx, dy = x2 - x1, y2 - y1
    t0, t1 = 0.0, 1.0
    for p, q in [(-dx, x1 - xmin), (dx, xmax - x1), (-dy, y1 - ymin), (dy, ymax - y1)]:
        if abs(p) < 1e-9:
            if q < 0.0:
                return False
        else:
            r = q / p
            if p < 0.0:
                if r > t1:
                    return False
                if r > t0:
                    t0 = r
            else:
                if r < t0:
                    return False
                if r < t1:
                    t1 = r
    return t0 <= t1


def line_clear_of_buildings(p1, p2) -> bool:
    return not any(segment_hits_box(p1, p2, b) for b in BUILDINGS)


def line_crosses_blocked(p1, p2, blocked_labels) -> bool:
    """Checks 12 points along the straight line p1->p2 against any BLOCKED corridor."""
    if not blocked_labels:
        return False
    for i in range(1, 12):
        frac = i / 12.0
        px = p1[0] + frac * (p2[0] - p1[0])
        py = p1[1] + frac * (p2[1] - p1[1])
        for a, b, label in SEGMENTS:
            if label in blocked_labels:
                if point_to_segment_dist(px, py, *NODES[a], *NODES[b]) < 2.2:
                    return True
    return False


def pixel_to_world(cam_name: str, u: float, v: float, target_z: float):
    """Projects a camera pixel (u, v) onto the horizontal plane z = target_z."""
    cx, cy, cz, pitch, yaw = CAMERAS[cam_name]
    dx_l = 1.0
    dy_l = -(u - IMG_W * 0.5) / FOCAL
    dz_l = -(v - IMG_H * 0.5) / FOCAL

    cp, sp = math.cos(pitch), math.sin(pitch)
    cyaw, syaw = math.cos(yaw), math.sin(yaw)

    rx = dx_l * cp + dz_l * sp
    ry = dy_l
    rz = -dx_l * sp + dz_l * cp

    wx = rx * cyaw - ry * syaw
    wy = rx * syaw + ry * cyaw
    wz = rz

    if wz >= -1e-4:
        return None
    t = (target_z - cz) / wz
    if t <= 0.0 or t > 30.0:
        return None
    return (cx + t * wx, cy + t * wy, t)


def put_label(img, text, org, scale, color, thick=1):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), thick + 2)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick)


class CctvServerNode(Node):
    def __init__(self):
        super().__init__('cctv_server')
        self.tf_br = TransformBroadcaster(self)
        self.pub_pose = self.create_publisher(PoseStamped, '/cctv_pose', 10)
        self.pub_route = self.create_publisher(Path, '/planned_route', 10)
        self.pub_trail = self.create_publisher(Path, '/bot_trail', 10)
        self.pub_monitor = self.create_publisher(Image, '/cctv/monitor', 5)

        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_cb, 10)

        self.frames = {}
        self.detections = {}
        self.cam_barricades = {}
        self.blocked_corridors = set()
        self.barricade_hits = {}

        for cname in CAMERAS:
            self.create_subscription(
                Image, f'/cctv/{cname}/image',
                lambda msg, n=cname: self.image_cb(msg, n),
                5,
            )

        # Localization & handover state
        self.active_cam = None
        self.last_seen_cam = None
        self.handover_candidate = None
        self.handover_streak = 0
        self.filt_x = None
        self.filt_y = None
        self.filt_yaw = None

        # Odom & smooth map->odom TF state
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0
        self.has_odom = False
        self.tf_tx = 0.5
        self.tf_ty = 0.0
        self.tf_dyaw = 0.0
        self.tf_initialized = False

        # Live driven breadcrumb trail & active goal tracking
        self.trail_poses = []
        self.current_goal = None
        self.active_route_corridors = set()

        self.create_timer(0.05, self.publish_tf)        # 20 Hz map -> odom TF
        self.create_timer(0.10, self.fusion_tick)       # 10 Hz handover + smooth TF + trail
        self.create_timer(0.25, self.publish_monitor)   # 4 Hz live 2x4 split-screen monitor

        self.get_logger().info(
            'cctv_server started: 6 cameras | smooth TF | live /bot_trail + dynamic rerouting'
        )

    def odom_cb(self, msg: Odometry):
        self.odom_x = msg.pose.pose.position.x
        self.odom_y = msg.pose.pose.position.y
        self.odom_yaw = quat_to_yaw(msg.pose.pose.orientation)
        self.has_odom = True

    def find_blobs(self, mask, min_px=3):
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        blobs = []
        for c in cnts:
            x, y, w, h = cv2.boundingRect(c)
            roi = mask[y:y + h, x:x + w]
            px_count = cv2.countNonZero(roi)
            if px_count < min_px:
                continue
            M = cv2.moments(roi, True)
            if M['m00'] > 0:
                blobs.append((x + M['m10'] / M['m00'], y + M['m01'] / M['m00'], float(px_count)))
        return blobs

    def image_cb(self, msg: Image, cam_name: str):
        raw = np.frombuffer(msg.data, dtype=np.uint8)
        ch = 3 if '8' in msg.encoding else 1
        if raw.size != msg.height * msg.width * ch:
            return
        img = raw.reshape((msg.height, msg.width, ch))
        bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else img.copy()
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)

        now = self.get_clock().now().nanoseconds * 1e-9

        # 1. Track 2-color robot beacon (Cyan front + Magenta back)
        mask_c = cv2.inRange(hsv, (76, 100, 100), (104, 255, 255))
        mask_m = cv2.inRange(hsv, (136, 100, 100), (168, 255, 255))
        blobs_c = self.find_blobs(mask_c, min_px=3)
        blobs_m = self.find_blobs(mask_m, min_px=3)

        best_det = None
        for uc, vc, _ in blobs_c:
            wc = pixel_to_world(cam_name, uc, vc, BEACON_Z)
            if wc is None:
                continue
            for um, vm, _ in blobs_m:
                wm = pixel_to_world(cam_name, um, vm, BEACON_Z)
                if wm is None:
                    continue
                sep = math.hypot(wc[0] - wm[0], wc[1] - wm[1])
                if 0.12 <= sep <= 0.38:
                    rx = 0.5 * (wc[0] + wm[0])
                    ry = 0.5 * (wc[1] + wm[1])
                    ryaw = math.atan2(wc[1] - wm[1], wc[0] - wm[0])
                    px_sep = math.hypot(uc - um, vc - vm)
                    u_mid = 0.5 * (uc + um)
                    v_mid = 0.5 * (vc + vm)
                    edge_pen = math.hypot((u_mid - IMG_W * 0.5) / (IMG_W * 0.5),
                                          (v_mid - IMG_H * 0.5) / (IMG_H * 0.5))
                    cam_dist = 0.5 * (wc[2] + wm[2])
                    score = max(0.05, (1.2 - 0.5 * edge_pen) / (1.0 + 0.25 * cam_dist))
                    if best_det is None or score > best_det[3]:
                        best_det = (
                            rx, ry, ryaw, score, now,
                            (int(uc), int(vc)), (int(um), int(vm)),
                            cam_dist, px_sep,
                        )

        if best_det is not None:
            self.detections[cam_name] = best_det
        else:
            self.detections.pop(cam_name, None)

        # 2. Detect bright neon-red "CORRIDOR CLOSED" barricades
        mask_r1 = cv2.inRange(hsv, (0, 200, 170), (7, 255, 255))
        mask_r2 = cv2.inRange(hsv, (173, 200, 170), (179, 255, 255))
        mask_bar = cv2.bitwise_or(mask_r1, mask_r2)
        bar_blobs = self.find_blobs(mask_bar, min_px=300)

        seen_blocked = set()
        for ub, vb, _ in bar_blobs:
            wb = pixel_to_world(cam_name, ub, vb, BARRICADE_Z)
            if wb is None:
                continue
            bx, by, _ = wb
            best_seg = None
            best_d = 2.5
            for a, b, label in SEGMENTS:
                d = point_to_segment_dist(bx, by, *NODES[a], *NODES[b])
                if d < best_d:
                    best_d = d
                    best_seg = label
            if best_seg:
                seen_blocked.add(best_seg)
                cv2.circle(bgr, (int(ub), int(vb)), 14, (0, 0, 255), 3)
                put_label(bgr, f'BLOCKED: {best_seg}', (max(8, int(ub) - 60), max(25, int(vb) - 18)),
                          0.55, (0, 0, 255), 2)

        self.cam_barricades[cam_name] = seen_blocked
        self.frames[cam_name] = bgr

    def update_trail(self, x: float, y: float):
        if self.trail_poses:
            lx = self.trail_poses[-1].pose.position.x
            ly = self.trail_poses[-1].pose.position.y
            if math.hypot(x - lx, y - ly) < 0.12:
                return
        stamp = self.get_clock().now().to_msg()
        ps = PoseStamped()
        ps.header.stamp = stamp
        ps.header.frame_id = 'map'
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        ps.pose.orientation.w = 1.0
        self.trail_poses.append(ps)
        if len(self.trail_poses) > 1500:
            self.trail_poses = self.trail_poses[-1500:]

        path_msg = Path()
        path_msg.header.stamp = stamp
        path_msg.header.frame_id = 'map'
        path_msg.poses = self.trail_poses
        self.pub_trail.publish(path_msg)

    def fusion_tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9

        # --- A. Update global corridor BLOCKED / OPEN status ---
        raw_blocked = set()
        for s in self.cam_barricades.values():
            raw_blocked |= s

        prev_blocked = set(self.blocked_corridors)
        for _, _, label in SEGMENTS:
            if label in raw_blocked:
                self.barricade_hits[label] = min(6, self.barricade_hits.get(label, 0) + 1)
            else:
                self.barricade_hits[label] = max(0, self.barricade_hits.get(label, 0) - 1)
            if self.barricade_hits[label] >= 3:
                self.blocked_corridors.add(label)
            elif self.barricade_hits[label] == 0:
                self.blocked_corridors.discard(label)

        newly_blocked = self.blocked_corridors - prev_blocked
        newly_opened = prev_blocked - self.blocked_corridors
        for lbl in newly_blocked:
            self.get_logger().warn(f'CCTV ALERT: Corridor [{lbl}] is now BLOCKED by barricade!')
        for lbl in newly_opened:
            self.get_logger().info(f'CCTV UPDATE: Corridor [{lbl}] is now OPEN again.')

        if self.current_goal is not None and (newly_blocked & self.active_route_corridors):
            self.get_logger().warn('Active route obstructed! CCTV server computing live detour...')
            self.compute_and_publish_route(self.current_goal)

        # --- B. Camera selection & smooth hysteresis handover ---
        valid = {k: v for k, v in self.detections.items() if (now - v[4]) < 0.6}
        if not valid:
            if self.active_cam is not None:
                self.get_logger().warn(
                    f'CCTV LOST (last cam: {self.active_cam}) -> holding TF, robot on /odom fallback'
                )
                self.last_seen_cam = self.active_cam
                self.active_cam = None
                self.handover_candidate = None
                self.handover_streak = 0
            # Keep updating the driven trail smoothly from corrected odom during brief blind spots
            if self.has_odom and self.tf_initialized:
                c, s = math.cos(self.tf_dyaw), math.sin(self.tf_dyaw)
                px = self.tf_tx + (self.odom_x * c - self.odom_y * s)
                py = self.tf_ty + (self.odom_x * s + self.odom_y * c)
                self.update_trail(px, py)
            return

        best_cam = max(valid.keys(), key=lambda k: valid[k][3])
        if self.active_cam is None or self.active_cam not in valid:
            old = self.active_cam or self.last_seen_cam
            self.active_cam = best_cam
            self.handover_candidate = None
            self.handover_streak = 0
            if old is None:
                self.get_logger().info(f'CCTV LOCKED on [{self.active_cam}]')
            elif old != self.active_cam:
                self.get_logger().info(f'HANDOVER (reacquire/rescue): {old} -> {self.active_cam}')
            else:
                self.get_logger().info(f'CCTV REACQUIRED on [{self.active_cam}]')
        elif best_cam != self.active_cam:
            cur_score = valid[self.active_cam][3]
            cand_score = valid[best_cam][3]
            if cand_score > cur_score * 1.15:
                if self.handover_candidate == best_cam:
                    self.handover_streak += 1
                else:
                    self.handover_candidate = best_cam
                    self.handover_streak = 1
                if self.handover_streak >= 3:
                    self.get_logger().info(
                        f'HANDOVER: {self.active_cam} (score={cur_score:.2f}) -> '
                        f'{best_cam} (score={cand_score:.2f})'
                    )
                    self.active_cam = best_cam
                    self.handover_candidate = None
                    self.handover_streak = 0
            else:
                self.handover_candidate = None
                self.handover_streak = 0

        rx, ry, ryaw, _, _, _, _, cam_dist, px_sep = valid[self.active_cam]
        yaw_reliable = (cam_dist < 10.0 and px_sep >= 7.0)

        # --- C. Drift-correct map -> odom smoothly (no lag rubber-banding or pixel jitter) ---
        if self.has_odom:
            if not self.tf_initialized:
                self.tf_dyaw = wrap_angle(ryaw - self.odom_yaw)
                c, s = math.cos(self.tf_dyaw), math.sin(self.tf_dyaw)
                self.tf_tx = rx - (self.odom_x * c - self.odom_y * s)
                self.tf_ty = ry - (self.odom_x * s + self.odom_y * c)
                self.tf_initialized = True
            else:
                # 1. Gentle yaw correction only at close range & outside a 3-deg deadband
                if yaw_reliable:
                    meas_dyaw = wrap_angle(ryaw - self.odom_yaw)
                    dyaw_err = wrap_angle(meas_dyaw - self.tf_dyaw)
                    if math.radians(3.0) < abs(dyaw_err) < math.radians(25.0):
                        self.tf_dyaw = wrap_angle(self.tf_dyaw + 0.04 * dyaw_err)

                # 2. Compare raw unlagged camera (rx, ry) vs current odom-in-map
                c, s = math.cos(self.tf_dyaw), math.sin(self.tf_dyaw)
                pred_x = self.tf_tx + (self.odom_x * c - self.odom_y * s)
                pred_y = self.tf_ty + (self.odom_x * s + self.odom_y * c)
                err_x = rx - pred_x
                err_y = ry - pred_y
                err_d = math.hypot(err_x, err_y)

                # Ignore sub-8 cm pixel noise; pull larger real drift smoothly
                if err_d > 0.08:
                    gain = 0.06 if cam_dist < 10.0 else 0.03
                    self.tf_tx += gain * err_x
                    self.tf_ty += gain * err_y

            c, s = math.cos(self.tf_dyaw), math.sin(self.tf_dyaw)
            self.filt_x = self.tf_tx + (self.odom_x * c - self.odom_y * s)
            self.filt_y = self.tf_ty + (self.odom_x * s + self.odom_y * c)
            self.filt_yaw = wrap_angle(self.odom_yaw + self.tf_dyaw)
        else:
            self.filt_x, self.filt_y, self.filt_yaw = rx, ry, ryaw

        # Publish smooth /cctv_pose and update live /bot_trail
        ps = PoseStamped()
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.header.frame_id = 'map'
        ps.pose.position.x = float(self.filt_x)
        ps.pose.position.y = float(self.filt_y)
        ps.pose.orientation.z = math.sin(self.filt_yaw * 0.5)
        ps.pose.orientation.w = math.cos(self.filt_yaw * 0.5)
        self.pub_pose.publish(ps)
        self.update_trail(self.filt_x, self.filt_y)

    def publish_tf(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = 'odom'
        t.transform.translation.x = float(self.tf_tx)
        t.transform.translation.y = float(self.tf_ty)
        t.transform.rotation.z = math.sin(self.tf_dyaw * 0.5)
        t.transform.rotation.w = math.cos(self.tf_dyaw * 0.5)
        self.tf_br.sendTransform(t)

    def goal_cb(self, msg: PoseStamped):
        self.current_goal = (msg.pose.position.x, msg.pose.position.y)
        self.trail_poses = []  # Start a fresh live trail for the new trip
        self.compute_and_publish_route(self.current_goal)

    def compute_and_publish_route(self, goal):
        start = (self.filt_x if self.filt_x is not None else 0.5,
                 self.filt_y if self.filt_y is not None else 0.0)

        # Go direct whenever no building and no BLOCKED corridor is on the straight line
        direct_ok = (
            line_clear_of_buildings(start, goal)
            and not line_crosses_blocked(start, goal, self.blocked_corridors)
        )

        if direct_ok:
            waypoints = [goal]
            used_corridors = set()
        else:
            pts = dict(NODES)
            pts['START'] = start
            pts['GOAL'] = goal
            adj = {k: [] for k in pts}
            edge_label = {}

            for a, b, label in SEGMENTS:
                if label in self.blocked_corridors:
                    continue
                adj[a].append(b)
                adj[b].append(a)
                edge_label[(a, b)] = label
                edge_label[(b, a)] = label

            for name, coord in NODES.items():
                if line_clear_of_buildings(start, coord) and not line_crosses_blocked(start, coord, self.blocked_corridors):
                    adj['START'].append(name)
                if line_clear_of_buildings(coord, goal) and not line_crosses_blocked(coord, goal, self.blocked_corridors):
                    adj[name].append('GOAL')

            if not adj['START']:
                adj['START'].append(min(NODES, key=lambda k: math.hypot(start[0] - NODES[k][0], start[1] - NODES[k][1])))
            if not any('GOAL' in adj[k] for k in NODES):
                nearest = min(NODES, key=lambda k: math.hypot(goal[0] - NODES[k][0], goal[1] - NODES[k][1]))
                adj[nearest].append('GOAL')

            pq = [(math.hypot(goal[0] - start[0], goal[1] - start[1]), 0.0, 'START', ['START'])]
            best_g = {'START': 0.0}
            found_path = None
            while pq:
                _, g, u, path = heapq.heappop(pq)
                if u == 'GOAL':
                    found_path = path
                    break
                if g > best_g.get(u, float('inf')):
                    continue
                for v in adj[u]:
                    ng = g + math.hypot(pts[u][0] - pts[v][0], pts[u][1] - pts[v][1])
                    if ng < best_g.get(v, float('inf')):
                        best_g[v] = ng
                        h = math.hypot(goal[0] - pts[v][0], goal[1] - pts[v][1])
                        heapq.heappush(pq, (ng + h, ng, v, path + [v]))

            if found_path is None:
                self.get_logger().error('No open corridor route available to goal!')
                return
            waypoints = [pts[k] for k in found_path[1:]]
            used_corridors = {
                edge_label[(found_path[i], found_path[i + 1])]
                for i in range(len(found_path) - 1)
                if (found_path[i], found_path[i + 1]) in edge_label
            }

        self.active_route_corridors = used_corridors
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = 'map'
        for wx, wy in [start] + waypoints:
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x = float(wx)
            ps.pose.position.y = float(wy)
            ps.pose.orientation.w = 1.0
            path_msg.poses.append(ps)
        self.pub_route.publish(path_msg)

        corr_str = ' -> '.join(sorted(used_corridors)) if used_corridors else 'DIRECT'
        blk_str = ', '.join(sorted(self.blocked_corridors)) if self.blocked_corridors else 'NONE'
        self.get_logger().info(f'CCTV ROUTE [{corr_str}] (blocked: {blk_str})')

    def publish_monitor(self):
        tw, th = 320, 240
        tiles = []
        cam_order = ['cctv_sw', 'cctv_smid', 'cctv_se', 'cctv_central', 'cctv_west', 'cctv_north']
        for cname in cam_order:
            if cname in self.frames:
                tile = cv2.resize(self.frames[cname], (tw, th))
            else:
                tile = np.zeros((th, tw, 3), dtype=np.uint8)

            det = self.detections.get(cname)
            is_active = (cname == self.active_cam)
            border_col = (0, 255, 0) if is_active else (90, 90, 90)
            cv2.rectangle(tile, (2, 2), (tw - 3, th - 3), border_col, 3 if is_active else 1)

            if det is not None:
                pc, pm = det[5], det[6]
                cv2.circle(tile, (pc[0] // 2, pc[1] // 2), 6, (255, 255, 0), 2)
                cv2.circle(tile, (pm[0] // 2, pm[1] // 2), 6, (255, 0, 255), 2)
                cv2.line(tile, (pm[0] // 2, pm[1] // 2), (pc[0] // 2, pc[1] // 2), (0, 255, 0), 2)

            tag = f'{cname.upper()} [ACTIVE]' if is_active else cname.upper()
            put_label(tile, tag, (10, 22), 0.52, (0, 255, 0) if is_active else (240, 240, 240), 1)
            tiles.append(tile)

        dash = np.full((th, tw * 2, 3), 25, dtype=np.uint8)
        cv2.putText(dash, 'CCTV CONTROL CENTER (6 CAMERAS)', (18, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2)
        if self.filt_x is not None:
            pose_txt = f'BOT: ({self.filt_x:.2f}, {self.filt_y:.2f})  yaw={math.degrees(self.filt_yaw):+.0f}deg'
        else:
            pose_txt = 'BOT: SEARCHING...'
        cv2.putText(dash, pose_txt, (18, 66), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)

        if self.active_cam is not None:
            cam_d = self.detections[self.active_cam][7] if self.active_cam in self.detections else 0.0
            cv2.putText(dash, f'ACTIVE CAM: {self.active_cam} (dist={cam_d:.1f}m)', (18, 96),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 1)
        else:
            cv2.putText(dash, 'ACTIVE CAM: LOST (ODOM FALLBACK)', (18, 96),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 165, 255), 2)

        cv2.putText(dash, 'CORRIDOR STATUS:', (18, 134), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (200, 200, 200), 1)
        corrs = ['SOUTH_W', 'SOUTH_E', 'WEST', 'CENTRAL', 'NORTH_W', 'NORTH_E', 'EAST']
        for idx, lbl in enumerate(corrs):
            is_blk = lbl in self.blocked_corridors
            col = (0, 0, 255) if is_blk else (0, 220, 0)
            cx_off = 22 if idx < 4 else 330
            cy_off = 160 + (idx % 4) * 21
            cv2.putText(dash, f'{lbl:8s}: {"BLOCKED" if is_blk else "OPEN"}', (cx_off, cy_off),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1)

        row1 = np.hstack(tiles[0:4])
        row2 = np.hstack([tiles[4], tiles[5], dash])
        grid = np.vstack([row1, row2])

        out = Image()
        out.header.stamp = self.get_clock().now().to_msg()
        out.height, out.width = grid.shape[:2]
        out.encoding = 'bgr8'
        out.step = grid.shape[1] * 3
        out.data = grid.tobytes()
        self.pub_monitor.publish(out)


def main():
    rclpy.init()
    node = CctvServerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
