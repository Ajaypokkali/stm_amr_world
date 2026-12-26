#!/usr/bin/env python3
from collections import deque
import json
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PointStamped, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class GuideFSMNode(Node):
    def __init__(self):
        super().__init__('guide_fsm')

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.has_odom = False
        self.use_cctv = False
        self.last_cctv_t = 0.0

        # Raw wheel odometry + cached map->odom transform for drift-free blind-spot fallback
        self.raw_odom_x = 0.0
        self.raw_odom_y = 0.0
        self.raw_odom_yaw = 0.0
        self.has_raw_odom = False
        self.tf_tx = 0.5
        self.tf_ty = 0.0
        self.tf_dyaw = 0.0

        self.waypoints = deque()
        self.scan_ranges = None
        self.scan_angle_min = -math.pi
        self.scan_angle_inc = math.radians(1.0)
        self.persons = []

        self.person_y_hist = deque()
        self.yield_until = 0.0
        self.last_wz = 0.0

        # Obstacle-pass (Bug2-lite) short-term memory
        self.bumper_dir = 0.0
        self.pass_dir = 0.0
        self.pass_hit_dist = 0.0
        self.pass_clear_since = None
        self.last_log_t = 0.0
        self.state = 'IDLE'

        # Tunable corridor & safety parameters (portable straight to C on STM32N6)
        self.max_speed = 0.38
        self.pass_speed = 0.28
        self.tailgate_speed = 0.14
        self.max_wz = 0.80
        self.goal_tol = 0.55
        self.robot_half_width = 0.24
        self.safe_clearance = 0.55
        self.bumper_stop_dist = 0.36
        self.bumper_release_dist = 0.50
        self.target_side_dist = 0.58
        self.side_lost_dist = 1.05
        self.person_react_dist = 2.4
        self.lane_blocked_dist = 1.20
        self.tailgate_stop_dist = 0.65

        self.create_subscription(PoseStamped, '/cctv_pose', self.cctv_cb, 10)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_subscription(PointStamped, '/clicked_point', self.waypoint_cb, 10)
        self.create_subscription(Path, '/planned_route', self.route_cb, 10)
        self.create_subscription(LaserScan, '/fused_scan', self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(String, '/detected_persons', self.persons_cb, 10)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)

        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info('guide_fsm started (tight pathing + map-aligned odom fallback).')

    def cctv_cb(self, msg: PoseStamped):
        self.x = msg.pose.position.x
        self.y = msg.pose.position.y
        self.yaw = quat_to_yaw(msg.pose.orientation)
        self.has_odom = True
        self.use_cctv = True
        self.last_cctv_t = self.get_clock().now().nanoseconds * 1e-9

        # Cache map -> odom alignment so blind-spot fallback stays in map coordinates
        if self.has_raw_odom:
            dyaw = wrap_angle(self.yaw - self.raw_odom_yaw)
            c, s = math.cos(dyaw), math.sin(dyaw)
            self.tf_dyaw = dyaw
            self.tf_tx = self.x - (self.raw_odom_x * c - self.raw_odom_y * s)
            self.tf_ty = self.y - (self.raw_odom_x * s + self.raw_odom_y * c)

    def odom_cb(self, msg: Odometry):
        self.raw_odom_x = msg.pose.pose.position.x
        self.raw_odom_y = msg.pose.pose.position.y
        self.raw_odom_yaw = quat_to_yaw(msg.pose.pose.orientation)
        self.has_raw_odom = True

        now = self.get_clock().now().nanoseconds * 1e-9
        if self.use_cctv and (now - self.last_cctv_t) < 1.0:
            return

        # Transform wheel odometry into map frame using last CCTV lock
        c, s = math.cos(self.tf_dyaw), math.sin(self.tf_dyaw)
        self.x = self.tf_tx + (self.raw_odom_x * c - self.raw_odom_y * s)
        self.y = self.tf_ty + (self.raw_odom_x * s + self.raw_odom_y * c)
        self.yaw = wrap_angle(self.raw_odom_yaw + self.tf_dyaw)
        self.has_odom = True

    def reset_pass(self):
        self.pass_dir = 0.0
        self.pass_clear_since = None

    def waypoint_cb(self, msg: PointStamped):
        pt = (msg.point.x, msg.point.y)
        self.waypoints.append(pt)
        self.get_logger().info(f'Queued corner waypoint #{len(self.waypoints)}: ({pt[0]:.2f}, {pt[1]:.2f})')

    def route_cb(self, msg: Path):
        if len(msg.poses) < 2:
            return
        self.waypoints.clear()
        for ps in msg.poses[1:]:
            self.waypoints.append((ps.pose.position.x, ps.pose.position.y))
        self.reset_pass()
        self.bumper_dir = 0.0
        self.get_logger().info(f'Loaded {len(self.waypoints)} live waypoints from CCTV server.')

    def scan_cb(self, msg: LaserScan):
        self.scan_ranges = msg.ranges
        self.scan_angle_min = msg.angle_min
        self.scan_angle_inc = msg.angle_increment

    def persons_cb(self, msg: String):
        try:
            self.persons = json.loads(msg.data)
        except Exception:
            self.persons = []

    def sector_min(self, deg_lo: float, deg_hi: float) -> float:
        if not self.scan_ranges:
            return float('inf')
        lo_rad = math.radians(deg_lo)
        hi_rad = math.radians(deg_hi)
        best = float('inf')
        n = len(self.scan_ranges)
        i_lo = max(0, int((lo_rad - self.scan_angle_min) / self.scan_angle_inc))
        i_hi = min(n - 1, int((hi_rad - self.scan_angle_min) / self.scan_angle_inc))
        for i in range(i_lo, i_hi + 1):
            r = self.scan_ranges[i]
            if math.isfinite(r) and 0.05 <= r <= 4.2 and r < best:
                best = r
        return best

    def get_valid_rays(self):
        rays = []
        if not self.scan_ranges:
            return rays
        for i, r in enumerate(self.scan_ranges):
            if math.isfinite(r) and 0.05 <= r <= 4.2:
                ang = self.scan_angle_min + i * self.scan_angle_inc
                if abs(ang) <= math.radians(102.0):
                    rays.append((r, ang))
        return rays

    def swept_clearance(self, cand_rad: float, rays) -> float:
        clearance = 3.5
        for r, ray_ang in rays:
            diff = wrap_angle(ray_ang - cand_rad)
            if abs(diff) < 1.5708:
                if abs(r * math.sin(diff)) < self.robot_half_width:
                    along = r * math.cos(diff)
                    if along < clearance:
                        clearance = along
        return clearance

    def pick_best_heading(self, desired_rel_rad: float, rays, extra_bias_rad: float = 0.0):
        target = wrap_angle(desired_rel_rad + extra_bias_rad)
        best_ang = None
        best_score = -1e9
        best_clear = 0.0

        for deg in range(-85, 90, 5):
            cand = math.radians(deg)
            clearance = self.swept_clearance(cand, rays)
            if clearance < self.safe_clearance:
                continue
            err = abs(wrap_angle(cand - target))
            # Prefer shortest heading toward goal; only nudge around close obstacles
            score = -2.2 * err + 0.35 * min(clearance, 2.0)
            if score > best_score:
                best_score = score
                best_ang = cand
                best_clear = clearance
        return best_ang, best_clear

    def set_state(self, new_state: str, detail: str = ''):
        if self.state != new_state:
            self.state = new_state
            self.get_logger().info(f'STATE -> {new_state}' + (f' ({detail})' if detail else ''))

    def log_telemetry(self, now, front_s, left_c, right_c, dist_goal, goal_rel, n_persons):
        if now - self.last_log_t >= 1.0:
            self.last_log_t = now
            src = 'CCTV' if (self.use_cctv and (now - self.last_cctv_t) < 1.0) else 'ODOM'
            self.get_logger().info(
                f'[{self.state}|{src}] goal={dist_goal:.2f}m ({math.degrees(goal_rel):+.0f}deg) '
                f'F={front_s:.2f} L={left_c:.2f} R={right_c:.2f} pass={self.pass_dir:+.0f} p={n_persons}'
            )

    def control_loop(self):
        cmd = Twist()
        if not self.has_odom or not self.waypoints or self.scan_ranges is None:
            self.pub_cmd.publish(cmd)
            return

        goal = self.waypoints[0]
        dx = goal[0] - self.x
        dy = goal[1] - self.y
        dist_goal = math.hypot(dx, dy)
        if dist_goal < self.goal_tol:
            reached = self.waypoints.popleft()
            self.reset_pass()
            self.bumper_dir = 0.0
            if self.waypoints:
                self.set_state('NEXT_WAYPOINT', f'cleared ({reached[0]:.1f}, {reached[1]:.1f}), {len(self.waypoints)} left')
            else:
                self.set_state('GOAL_REACHED', f'arrived at ({reached[0]:.1f}, {reached[1]:.1f})')
                self.pub_cmd.publish(cmd)
                return
            goal = self.waypoints[0]
            dx = goal[0] - self.x
            dy = goal[1] - self.y
            dist_goal = math.hypot(dx, dy)

        goal_rel = wrap_angle(math.atan2(dy, dx) - self.yaw)
        now = self.get_clock().now().nanoseconds * 1e-9

        left_clear = self.sector_min(25.0, 85.0)
        right_clear = self.sector_min(-85.0, -25.0)
        front_min = self.sector_min(-25.0, 25.0)
        front_shield = self.sector_min(-32.0, 32.0)
        rays = self.get_valid_rays()

        # 0. HARD BUMPER SHIELD
        if self.bumper_dir != 0.0:
            if front_shield < self.bumper_release_dist:
                cmd.linear.x = 0.0
                cmd.angular.z = 0.65 * self.bumper_dir
                self.last_wz = cmd.angular.z
                self.log_telemetry(now, front_shield, left_clear, right_clear, dist_goal, goal_rel, len(self.persons))
                self.pub_cmd.publish(cmd)
                return
            self.bumper_dir = 0.0

        if front_shield < self.bumper_stop_dist:
            if self.pass_dir == 0.0:
                self.pass_dir = 1.0 if left_clear >= right_clear else -1.0
                self.pass_hit_dist = dist_goal
                self.pass_clear_since = None
            self.bumper_dir = self.pass_dir
            self.set_state('BUMPER_AVOID', f'F={front_shield:.2f}m -> latched {"left" if self.pass_dir > 0 else "right"}')
            cmd.linear.x = 0.0
            cmd.angular.z = 0.65 * self.bumper_dir
            self.last_wz = cmd.angular.z
            self.log_telemetry(now, front_shield, left_clear, right_clear, dist_goal, goal_rel, len(self.persons))
            self.pub_cmd.publish(cmd)
            return

        # 1. Fuse YOLO26n person bearings (h_norm >= 0.18 ignores far-away walkers)
        closest_person = None
        for p in self.persons:
            if p.get('h_norm', 0.0) < 0.18:
                continue
            b_deg = math.degrees(p['bearing_rad'])
            p_dist = self.sector_min(b_deg - 8.0, b_deg + 8.0)
            if p_dist < self.person_react_dist and abs(b_deg) < 35.0:
                if closest_person is None or p_dist < closest_person[0]:
                    closest_person = (p_dist, p['bearing_rad'])

        # 2. Perpendicular-crosser detector
        if closest_person is not None and abs(self.last_wz) < 0.25:
            p_dist, p_bear = closest_person
            y_lat = p_dist * math.sin(p_bear)
            self.person_y_hist.append((now, y_lat))
            while len(self.person_y_hist) > 1 and (now - self.person_y_hist[0][0]) > 0.40:
                self.person_y_hist.popleft()
            if (now - self.person_y_hist[0][0]) >= 0.20:
                if abs(y_lat - self.person_y_hist[0][1]) >= 0.22:
                    self.yield_until = now + 0.70
        else:
            self.person_y_hist.clear()

        # --- STATE 1: YIELD_CROSSER ---
        if now < self.yield_until:
            self.set_state('YIELD_CROSSER', 'pausing straight until person crosses')
            self.last_wz = 0.0
            self.log_telemetry(now, front_shield, left_clear, right_clear, dist_goal, goal_rel, len(self.persons))
            self.pub_cmd.publish(cmd)
            return

        # --- STATE 2: TAILGATE or LANE_CHANGE ---
        lane_bias = 0.0
        if self.pass_dir == 0.0 and closest_person is not None and abs(math.degrees(closest_person[1])) < 22.0:
            p_dist, _ = closest_person
            if left_clear < self.lane_blocked_dist and right_clear < self.lane_blocked_dist:
                if p_dist <= self.tailgate_stop_dist or front_shield <= self.tailgate_stop_dist:
                    self.set_state('TAILGATE_HOLD', f'person at {p_dist:.2f}m, both lanes blocked')
                    self.last_wz = 0.0
                    self.log_telemetry(now, front_shield, left_clear, right_clear, dist_goal, goal_rel, len(self.persons))
                    self.pub_cmd.publish(cmd)
                    return
                self.set_state('TAILGATE', f'person at {p_dist:.2f}m, creeping slowly')
                cmd.linear.x = self.tailgate_speed
                cmd.angular.z = max(-0.3, min(0.3, 0.8 * goal_rel))
                self.last_wz = cmd.angular.z
                self.log_telemetry(now, front_shield, left_clear, right_clear, dist_goal, goal_rel, len(self.persons))
                self.pub_cmd.publish(cmd)
                return
            else:
                lane_bias = math.radians(30.0) if left_clear >= right_clear else math.radians(-30.0)
                self.set_state('LANE_CHANGE', f'person at {p_dist:.2f}m -> passing {"left" if lane_bias > 0 else "right"}')

        # --- STATE 3: PASS_OBSTACLE ---
        if self.pass_dir != 0.0:
            goal_clear = self.swept_clearance(goal_rel, rays) if abs(goal_rel) < math.radians(85.0) else 0.0
            goal_visible = abs(goal_rel) < math.radians(75.0) and goal_clear >= max(0.85, dist_goal - 0.10)
            direct_open = (
                abs(goal_rel) < math.radians(75.0)
                and goal_clear >= min(dist_goal, 1.15)
                and dist_goal < self.pass_hit_dist - 0.15
            )
            wide_open_front = abs(goal_rel) < math.radians(20.0) and front_shield > 1.5
            drifted_away = dist_goal > self.pass_hit_dist + 1.2
            if goal_visible or direct_open or wide_open_front or drifted_away:
                self.set_state('CRUISE', f'cleared obstacle (goal_clear={goal_clear:.2f}m)')
                self.reset_pass()
            else:
                box_side = self.sector_min(-98.0, -40.0) if self.pass_dir > 0 else self.sector_min(40.0, 98.0)
                if front_min < 0.68:
                    self.pass_clear_since = None
                    self.set_state('PASS_OBSTACLE', f'turning {"left" if self.pass_dir > 0 else "right"} past front face (F={front_min:.2f}m)')
                    cmd.linear.x = 0.0 if front_min < 0.48 else 0.10
                    cmd.angular.z = 0.68 * self.pass_dir
                elif box_side < self.side_lost_dist:
                    self.pass_clear_since = None
                    self.set_state('PASS_OBSTACLE', f'gliding along edge (side={box_side:.2f}m)')
                    err = self.target_side_dist - box_side
                    cmd.angular.z = max(-0.55, min(0.55, self.pass_dir * 1.4 * err))
                    cmd.linear.x = self.pass_speed
                else:
                    if self.pass_clear_since is None:
                        self.pass_clear_since = now
                    if (now - self.pass_clear_since) < 0.45:
                        self.set_state('PASS_OBSTACLE', 'clearing back corner straight')
                        cmd.linear.x = self.pass_speed
                        cmd.angular.z = 0.0
                    elif abs(goal_rel) > math.radians(45.0):
                        # Pivot in place instead of driving a giant U-turn arc
                        self.set_state('PASS_OBSTACLE', f'pivoting back toward goal ({math.degrees(goal_rel):+.0f}deg)')
                        cmd.linear.x = 0.0
                        cmd.angular.z = 0.70 if goal_rel > 0 else -0.70
                    else:
                        self.set_state('PASS_OBSTACLE', f'wrapping back toward goal ({math.degrees(goal_rel):+.0f}deg)')
                        cmd.linear.x = 0.24
                        cmd.angular.z = max(-0.65, min(0.65, 1.4 * goal_rel))
                self.last_wz = cmd.angular.z
                self.log_telemetry(now, front_shield, left_clear, right_clear, dist_goal, goal_rel, len(self.persons))
                self.pub_cmd.publish(cmd)
                return

        # --- STATE 4: CRUISE / TURN_TO_GOAL ---
        if abs(goal_rel) > math.radians(65.0):
            self.set_state('TURN_TO_GOAL', f'goal_rel={math.degrees(goal_rel):+.0f} deg')
            cmd.linear.x = 0.0
            cmd.angular.z = 0.70 if goal_rel > 0 else -0.70
            self.last_wz = cmd.angular.z
            self.log_telemetry(now, front_shield, left_clear, right_clear, dist_goal, goal_rel, len(self.persons))
            self.pub_cmd.publish(cmd)
            return

        best_ang, best_clear = self.pick_best_heading(goal_rel, rays, extra_bias_rad=lane_bias)
        if best_ang is None:
            self.pass_dir = 1.0 if left_clear >= right_clear else -1.0
            self.pass_hit_dist = dist_goal
            self.pass_clear_since = None
            self.set_state('PASS_OBSTACLE', f'boxed ahead -> latched {"left" if self.pass_dir > 0 else "right"}')
            cmd.linear.x = 0.0
            cmd.angular.z = 0.68 * self.pass_dir
            self.last_wz = cmd.angular.z
            self.log_telemetry(now, front_shield, left_clear, right_clear, dist_goal, goal_rel, len(self.persons))
            self.pub_cmd.publish(cmd)
            return

        if lane_bias == 0.0 and front_shield < 0.72 and abs(wrap_angle(best_ang - goal_rel)) > math.radians(45.0):
            self.pass_dir = 1.0 if best_ang >= goal_rel else -1.0
            self.pass_hit_dist = dist_goal
            self.pass_clear_since = None
            self.set_state('PASS_OBSTACLE', f'detour {math.degrees(best_ang):+.0f}deg -> latched {"left" if self.pass_dir > 0 else "right"}')
        elif lane_bias == 0.0:
            self.set_state('CRUISE', f'dist={dist_goal:.1f}m')

        wz = max(-self.max_wz, min(self.max_wz, 1.5 * best_ang))
        turn_scale = max(0.18, 1.0 - abs(best_ang) / math.radians(85.0))
        dist_scale = min(1.0, max(0.22, (best_clear - 0.38) / 1.0))
        cmd.linear.x = min(self.max_speed, self.max_speed * turn_scale * dist_scale)
        cmd.angular.z = wz
        self.last_wz = wz
        self.log_telemetry(now, front_shield, left_clear, right_clear, dist_goal, goal_rel, len(self.persons))
        self.pub_cmd.publish(cmd)


def main():
    rclpy.init()
    node = GuideFSMNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
