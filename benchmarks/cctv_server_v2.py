#!/usr/bin/env python3
"""
Stage 1 CCTV Server for stm_amr_world (world_university.sdf):
  - Dedicated 20 Hz map->odom TF broadcaster
  - 5 Hz per-camera throttling across the 4 nearest lazy cameras
  - Publishes /map with TRANSIENT_LOCAL QoS only on startup or barricade change
"""
import math
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32
import os
import cv2
import numpy as np
import yaml

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path, OccupancyGrid
from sensor_msgs.msg import Image
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

from grid_planner import LayeredGridPlanner

BENCH_DIR = os.path.expanduser("~/guide_robot_ws/benchmarks")

NAMED_PLACES = {
    "spawn": (-20.0, 2.0),
    "rest_room": (-35.0, 5.0),
    "lifts_north": (2.0, 5.0),
    "dsd_lab": (34.0, 2.0),
    "lifts_east": (42.0, 0.0),
    "courtyard_south": (25.0, -17.0),
    "courtyard_diag": (5.0, -7.0),
    "open_hall": (-29.0, -28.0),
    "lifts_west_mid": (-37.0, -44.0),
    "lift_south": (-38.0, -65.0),
}


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def rot_matrix_rpy(r: float, p: float, y: float) -> np.ndarray:
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def pixel_to_world(cam_cfg: dict, u: float, v: float, target_z: float):
    w, h, hfov = cam_cfg["width"], cam_cfg["height"], cam_cfg["hfov"]
    fx = (w * 0.5) / math.tan(hfov * 0.5)
    ray_cam = np.array([1.0, -(u - w * 0.5) / fx, -(v - h * 0.5) / fx])
    d = cam_cfg["R"] @ ray_cam
    if d[2] >= -1e-4:
        return None
    px, py, pz = cam_cfg["pose"][:3]
    t = (target_z - pz) / d[2]
    if t <= 0.0 or t > 45.0:
        return None
    return float(px + t * d[0]), float(py + t * d[1])


def msg_to_bgr(msg: Image) -> np.ndarray:
    arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1)
    if msg.encoding == "rgb8":
        return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
    return arr[:, :, :3].copy()


class CctvServerV2(Node):
    def __init__(self):
        super().__init__("cctv_server_v2")
        self.declare_parameter("spawn_x", -20.0)
        self.declare_parameter("spawn_y", 2.0)
        self.declare_parameter("spawn_yaw", 0.0)
        self.declare_parameter("active_cam_count", 4)

        self.spawn_x = float(self.get_parameter("spawn_x").value)
        self.spawn_y = float(self.get_parameter("spawn_y").value)
        self.spawn_yaw = float(self.get_parameter("spawn_yaw").value)
        self.active_cam_count = int(self.get_parameter("active_cam_count").value)

        self.planner = LayeredGridPlanner(os.path.join(BENCH_DIR, "floor_map.yaml"))
        with open(os.path.join(BENCH_DIR, "cctv_cameras.yaml"), "r") as f:
            raw_cams = yaml.safe_load(f).get("cameras", {})

        self.cameras = {}
        for name, c in raw_cams.items():
            c["R"] = rot_matrix_rpy(*c["pose"][3:6])
            self.cameras[name] = c

        self.bot_x, self.bot_y, self.bot_yaw = self.spawn_x, self.spawn_y, self.spawn_yaw
        self.tf_tx, self.tf_ty, self.tf_dyaw = self.spawn_x, self.spawn_y, self.spawn_yaw
        self.odom_x = self.odom_y = self.odom_yaw = 0.0
        self._prev_ox = self._prev_oy = self._prev_oyaw = 0.0
        self.have_odom = False
        self.have_imu = False
        self._last_imu_t = 0.0
        self.blind_dist = 0.0
        self._slew_dx = self._slew_dy = self._slew_dyaw = 0.0
        self.goal_xy = None

        self.cam_subs = {}
        self._last_cam_t = {}
        self.cam_bot_obs = {}
        self.cam_barricades = {}
        self.trail_pts = []
        self._map_published = False
        self._last_bar_sig = None

        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_pose = self.create_publisher(PoseStamped, "/cctv_pose", 10)
        self.pub_blind = self.create_publisher(Float32, "/blind_dist", 10)
        self.pub_route = self.create_publisher(Path, "/planned_route", 10)
        self.pub_full = self.create_publisher(Path, "/full_route", 10)
        self.pub_trail = self.create_publisher(Path, "/bot_trail", 10)
        self.pub_map = self.create_publisher(OccupancyGrid, "/map", map_qos)
        self.tf_br = TransformBroadcaster(self)

        self.create_subscription(Odometry, "/odom", self.odom_cb, 10)
        self.create_subscription(Imu, "/imu", self.imu_cb, 20)
        self.create_subscription(PoseStamped, "/goal_pose", self.goal_cb, 10)
        self.create_subscription(String, "/goal_place", self.place_cb, 10)

        # Fast 20 Hz TF + pose timer; 2 Hz planner; 1 Hz active camera selector
        self.create_timer(0.05, self.fusion_tick)
        self.create_timer(0.50, self.plan_tick)
        self.create_timer(1.00, self.update_active_cameras)

        self._has_fix = False
        self._outlier_count = 0
        self._last_obs_t = -1.0
        self.planner.set_camera_coverage([
            (c["pose"][0], c["pose"][1], c["pose"][5])
            for c in self.cameras.values()
            if len(c.get("pose", [])) >= 6
        ])
        self.update_active_cameras()
        self.get_logger().info(
            f"CCTV Server v2 ready: {len(self.cameras)} cams, grid={self.planner.nx}x{self.planner.ny}"
        )

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def update_active_cameras(self):
        ranked = sorted(
            self.cameras.keys(),
            key=lambda k: math.hypot(
                self.cameras[k]["pose"][0] - self.bot_x,
                self.cameras[k]["pose"][1] - self.bot_y,
            ),
        )
        desired = set(ranked[: self.active_cam_count])

        for k in list(self.cam_subs.keys()):
            if k not in desired:
                self.destroy_subscription(self.cam_subs.pop(k))
                self.cam_bot_obs.pop(k, None)

        for k in desired:
            if k not in self.cam_subs:
                topic = self.cameras[k]["topic"]
                self.cam_subs[k] = self.create_subscription(
                    Image, topic, lambda msg, cn=k: self.image_cb(msg, cn), 2
                )

    def imu_cb(self, msg: Imu):
        now = self._now()
        if self.have_imu:
            dt = now - self._last_imu_t
            if 0.0 < dt < 0.25:
                wz = float(msg.angular_velocity.z)
                self.bot_yaw = math.atan2(
                    math.sin(self.bot_yaw + wz * dt),
                    math.cos(self.bot_yaw + wz * dt),
                )
        self._last_imu_t = now
        self.have_imu = True

    def odom_cb(self, msg: Odometry):
        ox = float(msg.pose.pose.position.x)
        oy = float(msg.pose.pose.position.y)
        oyaw = float(quat_to_yaw(msg.pose.pose.orientation))
        if self.have_odom:
            dx_o = ox - self._prev_ox
            dy_o = oy - self._prev_oy
            c0, s0 = math.cos(self._prev_oyaw), math.sin(self._prev_oyaw)
            ds_fwd = c0 * dx_o + s0 * dy_o
            ds_lat = -s0 * dx_o + c0 * dy_o
            step = math.hypot(ds_fwd, ds_lat)
            if step < 1.0:
                # Use wheel-odom yaw only if IMU is absent/stale
                if not self.have_imu or (self._now() - self._last_imu_t) > 0.35:
                    dyaw_o = math.atan2(math.sin(oyaw - self._prev_oyaw), math.cos(oyaw - self._prev_oyaw))
                    self.bot_yaw = math.atan2(
                        math.sin(self.bot_yaw + dyaw_o),
                        math.cos(self.bot_yaw + dyaw_o),
                    )
                cb, sb = math.cos(self.bot_yaw), math.sin(self.bot_yaw)
                self.bot_x += ds_fwd * cb - ds_lat * sb
                self.bot_y += ds_fwd * sb + ds_lat * cb
                self.blind_dist += step
        self.odom_x, self.odom_y, self.odom_yaw = ox, oy, oyaw
        self._prev_ox, self._prev_oy, self._prev_oyaw = ox, oy, oyaw
        self.have_odom = True

    def goal_cb(self, msg: PoseStamped):
        self.goal_xy = (float(msg.pose.position.x), float(msg.pose.position.y))
        self.get_logger().info(f"New /goal_pose: ({self.goal_xy[0]:.2f}, {self.goal_xy[1]:.2f})")
        self.plan_tick()

    def place_cb(self, msg: String):
        name = msg.data.strip().lower()
        if name not in NAMED_PLACES:
            self.get_logger().warn(f"Unknown place '{name}'. Valid: {list(NAMED_PLACES.keys())}")
            return
        self.goal_xy = NAMED_PLACES[name]
        self.get_logger().info(f"Navigating to '{name}' -> {self.goal_xy}")
        self.plan_tick()

    def image_cb(self, msg: Image, cam_name: str):
        now = self._now()
        if (now - self._last_cam_t.get(cam_name, 0.0)) < 0.20:
            return
        self._last_cam_t[cam_name] = now

        bgr = msg_to_bgr(msg)
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        cam = self.cameras[cam_name]

        m_mask = cv2.inRange(hsv, (140, 110, 110), (170, 255, 255))
        c_mask = cv2.inRange(hsv, (80, 110, 110), (105, 255, 255))

        def largest_centroid(mask):
            n, _, stats, centroids = cv2.connectedComponentsWithStats(mask)
            best_i, best_a = -1, 10
            for i in range(1, n):
                if stats[i, cv2.CC_STAT_AREA] > best_a:
                    best_a, best_i = stats[i, cv2.CC_STAT_AREA], i
            return tuple(centroids[best_i]) if best_i > 0 else None

        m_uv = largest_centroid(m_mask)
        c_uv = largest_centroid(c_mask)
        if m_uv and c_uv and math.hypot(c_uv[0] - m_uv[0], c_uv[1] - m_uv[1]) >= 4.0:
            mp = pixel_to_world(cam, m_uv[0], m_uv[1], 0.42)
            cp = pixel_to_world(cam, c_uv[0], c_uv[1], 0.42)
            if mp and cp and 0.08 < math.hypot(mp[0] - cp[0], mp[1] - cp[1]) < 0.8:
                bx, by = 0.5 * (mp[0] + cp[0]), 0.5 * (mp[1] + cp[1])
                cam_dist = math.hypot(bx - cam["pose"][0], by - cam["pose"][1])
                if cam_dist <= 13.0:
                    byaw = math.atan2(cp[1] - mp[1], cp[0] - mp[0])
                    weight = 1.0 / max(cam_dist * cam_dist, 1.0)
                    self.cam_bot_obs[cam_name] = (bx, by, byaw, now, weight)

        r1 = cv2.inRange(hsv, (0, 185, 165), (6, 255, 255))
        r2 = cv2.inRange(hsv, (174, 185, 165), (180, 255, 255))
        rmask = cv2.bitwise_or(r1, r2)
        h_img = bgr.shape[0]
        n, _, stats, centroids = cv2.connectedComponentsWithStats(rmask)
        bars = []
        for i in range(1, n):
            if stats[i, cv2.CC_STAT_AREA] < 220:
                continue
            u = centroids[i][0]
            v = stats[i, cv2.CC_STAT_TOP] + stats[i, cv2.CC_STAT_HEIGHT]
            if v < h_img * 0.35:
                continue
            wp = pixel_to_world(cam, u, v, 0.05)
            if wp:
                key = f"{int(round(wp[0]))}_{int(round(wp[1]))}"
                bars.append((key, wp[0], wp[1], 0.55))
        self.cam_barricades[cam_name] = bars

    def fusion_tick(self):
        now = self._now()
        fresh = [v for v in self.cam_bot_obs.values() if (now - v[3]) < 0.6]
        pred_x, pred_y, pred_yaw = self.bot_x, self.bot_y, self.bot_yaw

        max_t = max((v[3] for v in fresh), default=-1.0)
        if fresh and max_t > self._last_obs_t:
            self._last_obs_t = max_t
            w_sum = sum(v[4] if len(v) > 4 else 1.0 for v in fresh)
            meas_x = float(sum(v[0] * (v[4] if len(v) > 4 else 1.0) for v in fresh) / w_sum)
            meas_y = float(sum(v[1] * (v[4] if len(v) > 4 else 1.0) for v in fresh) / w_sum)
            meas_yaw = float(math.atan2(
                sum(math.sin(v[2]) * (v[4] if len(v) > 4 else 1.0) for v in fresh),
                sum(math.cos(v[2]) * (v[4] if len(v) > 4 else 1.0) for v in fresh),
            ))

            err_pos = math.hypot(meas_x - pred_x, meas_y - pred_y)
            accept = True
            if self._has_fix and err_pos > 1.8:
                self._outlier_count += 1
                if self._outlier_count < 3:
                    accept = False
                else:
                    self._outlier_count = 0
            else:
                self._outlier_count = 0

            if accept:
                dy = math.atan2(math.sin(meas_yaw - pred_yaw), math.cos(meas_yaw - pred_yaw))
                if not self._has_fix:
                    self.bot_x, self.bot_y, self.bot_yaw = meas_x, meas_y, meas_yaw
                    self._slew_dx = self._slew_dy = self._slew_dyaw = 0.0
                    self._has_fix = True
                elif err_pos > 1.8:
                    # Confirmed re-acquisition after long blind leg: queue smooth slew (no teleport)
                    self._slew_dx = meas_x - pred_x
                    self._slew_dy = meas_y - pred_y
                    self._slew_dyaw = dy
                else:
                    # Normal CCTV tracking: blend gently into slew buffer
                    self._slew_dx = 0.30 * (meas_x - pred_x)
                    self._slew_dy = 0.30 * (meas_y - pred_y)
                    self._slew_dyaw = 0.25 * dy
                self.blind_dist = 0.0

        # Drain slew buffer smoothly at 20 Hz (max 0.12 m and 4 deg per tick)
        slew_d = math.hypot(self._slew_dx, self._slew_dy)
        if slew_d > 1e-4:
            step = min(slew_d, 0.12)
            k = step / slew_d
            self.bot_x += self._slew_dx * k
            self.bot_y += self._slew_dy * k
            self._slew_dx *= (1.0 - k)
            self._slew_dy *= (1.0 - k)
        if abs(self._slew_dyaw) > 1e-4:
            max_dyaw = math.radians(4.0)
            dy_step = max(-max_dyaw, min(max_dyaw, self._slew_dyaw))
            self.bot_yaw = math.atan2(
                math.sin(self.bot_yaw + dy_step),
                math.cos(self.bot_yaw + dy_step),
            )
            self._slew_dyaw -= dy_step

        self.pub_blind.publish(Float32(data=float(self.blind_dist)))

        stamp = self.get_clock().now().to_msg()
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = "map"
        pose.pose.position.x = self.bot_x
        pose.pose.position.y = self.bot_y
        pose.pose.orientation.z = math.sin(self.bot_yaw * 0.5)
        pose.pose.orientation.w = math.cos(self.bot_yaw * 0.5)
        self.pub_pose.publish(pose)

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = "map"
        tf.child_frame_id = "odom"
        dyaw = self.bot_yaw - self.odom_yaw
        cd, sd = math.cos(dyaw), math.sin(dyaw)
        tf.transform.translation.x = float(self.bot_x - (cd * self.odom_x - sd * self.odom_y))
        tf.transform.translation.y = float(self.bot_y - (sd * self.odom_x + cd * self.odom_y))
        tf.transform.rotation.z = float(math.sin(dyaw * 0.5))
        tf.transform.rotation.w = float(math.cos(dyaw * 0.5))
        self.tf_br.sendTransform(tf)

        if not self.trail_pts or math.hypot(self.bot_x - self.trail_pts[-1][0], self.bot_y - self.trail_pts[-1][1]) > 0.25:
            self.trail_pts.append((self.bot_x, self.bot_y))
            if len(self.trail_pts) > 2000:
                self.trail_pts.pop(0)
            self.pub_trail.publish(self._make_path(self.trail_pts, stamp))

    def _make_path(self, pts, stamp) -> Path:
        p = Path()
        p.header.stamp = stamp
        p.header.frame_id = "map"
        for x, y in pts:
            ps = PoseStamped()
            ps.header = p.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.orientation.w = 1.0
            p.poses.append(ps)
        return p

    def plan_tick(self):
        all_bars = [b for blist in self.cam_barricades.values() for b in blist]
        bar_sig = tuple(sorted(b[0] for b in all_bars))
        stamp = self.get_clock().now().to_msg()

        if (not self._map_published) or (bar_sig != self._last_bar_sig):
            self.planner.update_barricades(all_bars)
            self.pub_map.publish(self.planner.to_ros_occupancy_grid(stamp))
            self._map_published = True
            self._last_bar_sig = bar_sig

        if self.goal_xy is None:
            return
        res = self.planner.plan_receding_horizon((self.bot_x, self.bot_y), self.goal_xy)
        self.pub_route.publish(self._make_path(res["horizon"], stamp))
        self.pub_full.publish(self._make_path(res["full_path"], stamp))


def main():
    rclpy.init()
    node = CctvServerV2()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
