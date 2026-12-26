#!/usr/bin/env python3
"""
6x3 Live CCTV Monitor Wall for stm_amr_world (all 18 cameras):
  - Highlights active TRACKING camera(s) in bright green with beacon + heading overlay
  - Highlights NEAR handover cameras in amber
  - Boxes detected red barricades
  - Top HUD bar with fused pose, active tracking cameras, barricade count, and route state
  - Also publishes composite image to /cctv/monitor (bgr8)
"""
import math
import os
import time
import cv2
import numpy as np
import yaml

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import Image

BENCH_DIR = os.path.expanduser("~/guide_robot_ws/benchmarks")
COLS, ROWS = 6, 3
TILE_W, TILE_H = 300, 190
HUD_H = 44
NUM_CAMS = 18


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


def make_placeholder(cam_id: int) -> np.ndarray:
    tile = np.full((TILE_H, TILE_W, 3), 26, dtype=np.uint8)
    cv2.putText(tile, f"CAM {cam_id}", (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 220, 255), 2)
    cv2.putText(tile, "waiting...", (10, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (140, 140, 140), 1)
    cv2.rectangle(tile, (0, 0), (TILE_W - 1, TILE_H - 1), (60, 60, 60), 1)
    return tile


class CctvWall(Node):
    def __init__(self):
        super().__init__("cctv_wall")

        # Load camera geometry keyed by topic so it matches /cctv/cam_<id>/image reliably
        self.cam_cfg = {}
        cam_yaml = os.path.join(BENCH_DIR, "cctv_cameras.yaml")
        if os.path.exists(cam_yaml):
            with open(cam_yaml, "r") as f:
                raw_cams = yaml.safe_load(f).get("cameras", {})
            for _, c in raw_cams.items():
                c["R"] = rot_matrix_rpy(*c["pose"][3:6])
                self.cam_cfg[c["topic"]] = c

        self.tiles = {i: make_placeholder(i) for i in range(1, NUM_CAMS + 1)}
        self._last_rx = {i: 0.0 for i in range(1, NUM_CAMS + 1)}
        self.tracking_t = {i: 0.0 for i in range(1, NUM_CAMS + 1)}
        self.barricade_counts = {i: 0 for i in range(1, NUM_CAMS + 1)}

        self.bot_x, self.bot_y, self.bot_yaw = -20.0, 2.0, 0.0
        self.have_pose = False
        self.route_pts = 0

        self.pub_monitor = self.create_publisher(Image, "/cctv/monitor", 2)
        self.create_subscription(PoseStamped, "/cctv_pose", self.pose_cb, 10)
        self.create_subscription(Path, "/planned_route", self.route_cb, 10)

        self.subs = []
        for i in range(1, NUM_CAMS + 1):
            topic = f"/cctv/cam_{i}/image"
            sub = self.create_subscription(
                Image, topic, lambda msg, cid=i, tp=topic: self.image_cb(msg, cid, tp), 1
            )
            self.subs.append(sub)

        self.get_logger().info("CCTV Monitor Wall running (all 18 cams + tracking HUD + /cctv/monitor)")

    def pose_cb(self, msg: PoseStamped):
        self.bot_x = float(msg.pose.position.x)
        self.bot_y = float(msg.pose.position.y)
        self.bot_yaw = quat_to_yaw(msg.pose.orientation)
        self.have_pose = True

    def route_cb(self, msg: Path):
        self.route_pts = len(msg.poses)

    def _nearest_cam_ids(self, k: int = 4) -> set:
        dists = []
        for cid in range(1, NUM_CAMS + 1):
            c = self.cam_cfg.get(f"/cctv/cam_{cid}/image")
            if c is not None:
                d = math.hypot(c["pose"][0] - self.bot_x, c["pose"][1] - self.bot_y)
                dists.append((d, cid))
        dists.sort()
        return {cid for _, cid in dists[:k]}

    def image_cb(self, msg: Image, cam_id: int, topic: str):
        now = time.monotonic()
        if now - self._last_rx[cam_id] < 0.25:
            return
        self._last_rx[cam_id] = now

        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1)
        bgr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else arr[:, :, :3].copy()
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)

        h_orig, w_orig = bgr.shape[:2]
        sx, sy = TILE_W / float(w_orig), TILE_H / float(h_orig)
        tile = cv2.resize(bgr, (TILE_W, TILE_H), interpolation=cv2.INTER_LINEAR)

        # 1. Cyan (front) + Magenta (rear) beacon detection
        m_mask = cv2.inRange(hsv, (140, 110, 110), (170, 255, 255))
        c_mask = cv2.inRange(hsv, (80, 110, 110), (105, 255, 255))

        def largest_centroid(mask):
            n, _, stats, centroids = cv2.connectedComponentsWithStats(mask)
            best_i, best_a = -1, 4
            for i in range(1, n):
                if stats[i, cv2.CC_STAT_AREA] > best_a:
                    best_a, best_i = stats[i, cv2.CC_STAT_AREA], i
            return tuple(centroids[best_i]) if best_i > 0 else None

        m_uv = largest_centroid(m_mask)
        c_uv = largest_centroid(c_mask)
        tracked = False

        if m_uv and c_uv:
            cfg = self.cam_cfg.get(topic)
            if cfg is not None:
                mp = pixel_to_world(cfg, m_uv[0], m_uv[1], 0.42)
                cp = pixel_to_world(cfg, c_uv[0], c_uv[1], 0.42)
                if mp and cp and math.hypot(mp[0] - cp[0], mp[1] - cp[1]) < 0.8:
                    tracked = True
            elif math.hypot(m_uv[0] - c_uv[0], m_uv[1] - c_uv[1]) < 80.0:
                tracked = True

        if tracked:
            self.tracking_t[cam_id] = now
            mx, my = int(m_uv[0] * sx), int(m_uv[1] * sy)
            cx, cy = int(c_uv[0] * sx), int(c_uv[1] * sy)
            bx, by = (mx + cx) // 2, (my + cy) // 2
            cv2.circle(tile, (bx, by), 14, (0, 255, 0), 2)
            cv2.circle(tile, (cx, cy), 4, (255, 255, 0), -1)   # Cyan = front
            cv2.circle(tile, (mx, my), 4, (255, 0, 255), -1)   # Magenta = rear
            # Heading arrow (rear -> front, extended slightly for visibility)
            dx, dy = cx - mx, cy - my
            norm = max(math.hypot(dx, dy), 1e-3)
            ax = int(bx + 18.0 * dx / norm)
            ay = int(by + 18.0 * dy / norm)
            cv2.arrowedLine(tile, (bx, by), (ax, ay), (0, 255, 0), 2, tipLength=0.35)

        # 2. Red barricade detection
        r1 = cv2.inRange(hsv, (0, 140, 110), (8, 255, 255))
        r2 = cv2.inRange(hsv, (172, 140, 110), (180, 255, 255))
        rmask = cv2.bitwise_or(r1, r2)
        n, _, stats, _ = cv2.connectedComponentsWithStats(rmask)
        b_cnt = 0
        for i in range(1, n):
            if stats[i, cv2.CC_STAT_AREA] < 180:
                continue
            b_cnt += 1
            x0 = int(stats[i, cv2.CC_STAT_LEFT] * sx)
            y0 = int(stats[i, cv2.CC_STAT_TOP] * sy)
            x1 = int((stats[i, cv2.CC_STAT_LEFT] + stats[i, cv2.CC_STAT_WIDTH]) * sx)
            y1 = int((stats[i, cv2.CC_STAT_TOP] + stats[i, cv2.CC_STAT_HEIGHT]) * sy)
            cv2.rectangle(tile, (x0, y0), (x1, y1), (0, 0, 255), 2)
            cv2.putText(tile, "BAR", (x0, max(14, y0 - 3)), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 0, 255), 1)
        self.barricade_counts[cam_id] = b_cnt

        # 3. Border + status badges
        near_ids = self._nearest_cam_ids(4)
        is_tracking = (now - self.tracking_t[cam_id]) < 1.0

        cv2.rectangle(tile, (0, 0), (86, 24), (0, 0, 0), -1)
        if is_tracking:
            cv2.putText(tile, f"CAM {cam_id}", (6, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (0, 255, 0), 2)
            cv2.rectangle(tile, (TILE_W - 96, 0), (TILE_W, 24), (0, 160, 0), -1)
            cv2.putText(tile, "TRACKING", (TILE_W - 90, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (255, 255, 255), 2)
            cv2.rectangle(tile, (1, 1), (TILE_W - 2, TILE_H - 2), (0, 255, 0), 4)
        elif cam_id in near_ids:
            cv2.putText(tile, f"CAM {cam_id}", (6, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (0, 210, 255), 2)
            cv2.rectangle(tile, (TILE_W - 56, 0), (TILE_W, 24), (0, 130, 180), -1)
            cv2.putText(tile, "NEAR", (TILE_W - 50, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 255, 255), 1)
            cv2.rectangle(tile, (1, 1), (TILE_W - 2, TILE_H - 2), (0, 200, 255), 2)
        else:
            cv2.putText(tile, f"CAM {cam_id}", (6, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (180, 180, 180), 1)
            cv2.rectangle(tile, (0, 0), (TILE_W - 1, TILE_H - 1), (60, 60, 60), 1)

        self.tiles[cam_id] = tile

    def compose_frame(self) -> np.ndarray:
        now = time.monotonic()
        grid_rows = [
            np.hstack([self.tiles[r * COLS + c + 1] for c in range(COLS)])
            for r in range(ROWS)
        ]
        grid = np.vstack(grid_rows)

        # Top HUD bar
        hud = np.full((HUD_H, grid.shape[1], 3), 20, dtype=np.uint8)
        active = [f"CAM {cid}" for cid in range(1, NUM_CAMS + 1) if (now - self.tracking_t[cid]) < 1.0]
        if active:
            trk_txt = "TRACKING: " + ", ".join(active)
            trk_col = (0, 255, 0)
        else:
            trk_txt = "TRACKING: NONE (odom fallback)"
            trk_col = (0, 200, 255)

        pose_txt = (
            f"POSE: ({self.bot_x:+.2f}, {self.bot_y:+.2f})  yaw={math.degrees(self.bot_yaw):+.1f} deg"
            if self.have_pose else "POSE: waiting for /cctv_pose..."
        )
        total_bars = sum(self.barricade_counts.values())
        route_txt = f"ROUTE: {self.route_pts} pts" if self.route_pts > 0 else "ROUTE: IDLE"

        cv2.putText(hud, trk_txt, (16, 29), cv2.FONT_HERSHEY_SIMPLEX, 0.72, trk_col, 2)
        cv2.putText(hud, pose_txt, (560, 29), cv2.FONT_HERSHEY_SIMPLEX, 0.68, (235, 235, 235), 2)
        cv2.putText(hud, f"BARRICADES: {total_bars}", (1180, 29), cv2.FONT_HERSHEY_SIMPLEX, 0.68,
                    (0, 80, 255) if total_bars else (160, 160, 160), 2)
        cv2.putText(hud, route_txt, (1480, 29), cv2.FONT_HERSHEY_SIMPLEX, 0.68,
                    (255, 220, 0) if self.route_pts else (160, 160, 160), 2)

        return np.vstack([hud, grid])

    def publish_monitor_msg(self, frame: np.ndarray):
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.height, msg.width = frame.shape[:2]
        msg.encoding = "bgr8"
        msg.step = frame.shape[1] * 3
        msg.data = frame.tobytes()
        self.pub_monitor.publish(msg)


def main():
    rclpy.init()
    node = CctvWall()
    win = "CCTV Monitor Wall (press q to quit)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, 1680, 720)

    last_draw = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if now - last_draw >= 0.20:
                frame = node.compose_frame()
                cv2.imshow(win, frame)
                node.publish_monitor_msg(frame)
                last_draw = now
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27) or cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
                break
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
