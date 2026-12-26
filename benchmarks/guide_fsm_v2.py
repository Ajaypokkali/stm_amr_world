#!/usr/bin/env python3
"""
Stage 2+ Robot Controller: RPP + d_hard/d_soft Polar Fusion + Motion-Aware Pedestrian Logic.
"""
import json
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from rpp_controller import RegulatedPurePursuit


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class GuideFsmV2(Node):
    def __init__(self):
        super().__init__("guide_fsm_v2")
        self.declare_parameter("use_vision_scan", True)
        self.use_vision_scan = bool(self.get_parameter("use_vision_scan").value)

        self.rpp = RegulatedPurePursuit(
            v_max=1.00, w_max=1.60, lookahead_min=0.70, lookahead_max=1.40, goal_tol=0.35
        )

        self.rx = self.ry = self.ryaw = 0.0
        self.have_pose = False
        self.path_pts = []

        self.scan_ranges = None
        self.angle_min = -1.70
        self.angle_inc = 0.01745

        self.vis_ranges = None
        self.vis_angle_min = -0.759
        self.vis_angle_inc = 0.084
        self.vis_stamp = 0.0

        # ~0.5 s person track history: list of (t, dist, bearing)
        self.ped_hist = []
        self.ped_scale = 1.0
        self.ped_offset = 0.0
        self.ped_mode = "CLEAR"
        self.last_ped_t = 0.0
        self.last_status = ""

        self.create_subscription(PoseStamped, "/cctv_pose", self.pose_cb, 10)
        self.create_subscription(Path, "/planned_route", self.route_cb, 10)
        self.create_subscription(LaserScan, "/fused_scan", self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/vision_scan", self.vis_scan_cb, qos_profile_sensor_data)
        self.create_subscription(String, "/detected_persons", self.persons_cb, 10)
        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", 10)

        self.create_timer(0.05, self.control_loop)  # 20 Hz
        self.get_logger().info(
            f"Guide FSM v2+ ready (use_vision_scan={self.use_vision_scan})."
        )

    def pose_cb(self, msg: PoseStamped):
        self.rx = msg.pose.position.x
        self.ry = msg.pose.position.y
        self.ryaw = quat_to_yaw(msg.pose.orientation)
        self.have_pose = True

    def route_cb(self, msg: Path):
        self.path_pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def scan_cb(self, msg: LaserScan):
        self.scan_ranges = msg.ranges
        self.angle_min = msg.angle_min
        self.angle_inc = msg.angle_increment

    def vis_scan_cb(self, msg: LaserScan):
        if not self.use_vision_scan:
            return
        self.vis_ranges = msg.ranges
        self.vis_angle_min = msg.angle_min
        self.vis_angle_inc = msg.angle_increment
        self.vis_stamp = time.time()

    def _pick_dodge_sign(self, bearing: float) -> float:
        # If person is near dead-ahead, dodge toward whichever side has more corridor space
        if abs(bearing) < 0.22:
            return 1.0 if self.rpp.last_left_clear >= self.rpp.last_right_clear else -1.0
        # Person on right (bearing < 0) -> dodge left (+1); person on left (bearing > 0) -> dodge right (-1)
        return 1.0 if bearing < 0.0 else -1.0

    def persons_cb(self, msg: String):
        now = time.time()
        try:
            persons = json.loads(msg.data)
        except Exception:
            return

        # Filter to people in forward arc within 3.5 m
        front = []
        for p in persons:
            d = float(p.get("dist", 9.9))
            b = float(p.get("bearing", p.get("bearing_rad", 0.0)))
            if d < 3.5 and abs(b) < 0.72:
                front.append((d, b))

        if not front:
            self.ped_scale = 1.0
            self.ped_offset = 0.0
            self.ped_mode = "CLEAR"
            return

        # Track closest forward person over a ~0.5 s window
        d_now, b_now = min(front, key=lambda x: x[0])
        self.last_ped_t = now
        self.ped_hist.append((now, d_now, b_now))
        self.ped_hist = [h for h in self.ped_hist if (now - h[0]) <= 0.65]

        # Estimate relative radial speed d_dot (m/s) from oldest to newest point in track
        d_dot = 0.0
        if len(self.ped_hist) >= 2:
            t0, d0, b0 = self.ped_hist[0]
            dt = now - t0
            if dt >= 0.20 and abs(b_now - b0) < 0.40:
                d_dot = (d_now - d0) / dt

        # Convert relative range rate to rough person world speed along corridor
        # d_dot ≈ v_person_along_ray - v_robot  ->  v_person ≈ d_dot + v_robot
        v_bot = max(self.rpp._last_v, 0.0)
        v_person_est = d_dot + v_bot
        dodge_sign = self._pick_dodge_sign(b_now)

        if d_now > 2.8:
            self.ped_scale = 0.90
            self.ped_offset = 0.25 * dodge_sign
            self.ped_mode = "PRE_BIAS"
        elif abs(v_person_est) < 0.28:
            # Standing / chatting group -> NEVER stop; treat as static obstacle and dodge early
            self.ped_scale = 0.75 if d_now < 1.8 else 0.85
            self.ped_offset = 0.70 * dodge_sign
            self.ped_mode = "DODGE_STATIC"
        elif v_person_est <= -0.28:
            # Approaching head-on -> keep moving and bias cleanly to the open side
            self.ped_scale = 0.70 if d_now < 1.8 else 0.85
            self.ped_offset = 0.60 * dodge_sign
            self.ped_mode = "DODGE_ONCOMING"
        else:
            # Walking ahead in same direction -> overtake if open lane exists, else tail smoothly
            best_side = max(self.rpp.last_left_clear, self.rpp.last_right_clear)
            if best_side > 1.35:
                self.ped_scale = 0.85
                self.ped_offset = 0.65 * dodge_sign
                self.ped_mode = "OVERTAKE"
            else:
                self.ped_scale = max(0.35, min(0.85, (d_now - 0.85) / 1.35))
                self.ped_offset = 0.0
                self.ped_mode = "TAIL"

    def control_loop(self):
        cmd = Twist()
        if not self.have_pose or not self.path_pts:
            self.pub_cmd.publish(cmd)
            return

        now = time.time()
        # Clear stale pedestrian modifier if no detections for > 0.6 s
        if (now - self.last_ped_t) > 0.60:
            self.ped_scale = 1.0
            self.ped_offset = 0.0
            self.ped_mode = "CLEAR"

        # Ignore stale vision scan (> 0.6 s old)
        vis_ranges = self.vis_ranges if (self.use_vision_scan and (now - self.vis_stamp) < 0.60) else None

        v, w, status = self.rpp.compute(
            self.rx, self.ry, self.ryaw,
            self.path_pts,
            scan_ranges=self.scan_ranges,
            angle_min=self.angle_min,
            angle_inc=self.angle_inc,
            vis_ranges=vis_ranges,
            vis_angle_min=self.vis_angle_min,
            vis_angle_inc=self.vis_angle_inc,
            ped_speed_scale=self.ped_scale,
            ped_lat_offset=self.ped_offset,
        )
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self.pub_cmd.publish(cmd)

        full_status = f"{status}|{self.ped_mode}"
        if full_status != self.last_status:
            self.get_logger().info(
                f"[{full_status}] pos=({self.rx:.2f}, {self.ry:.2f}) v={v:.2f} w={w:.2f} lat={self.ped_offset:+.2f}"
            )
            self.last_status = full_status


def main():
    rclpy.init()
    node = GuideFsmV2()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
