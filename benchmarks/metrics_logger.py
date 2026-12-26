#!/usr/bin/env python3
import csv, math, os, time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan

CSV_PATH = os.path.expanduser("~/guide_robot_ws/benchmarks/baseline_metrics.csv")

class MetricsLogger(Node):
    def __init__(self):
        super().__init__("metrics_logger")
        self.pose = None
        self.goal = None
        self.start_t = None
        self.path_len = 0.0
        self.opt_len = 0.0
        self.stall_s = 0.0
        self.near_col = 0
        self.reroutes = 0
        self.last_pose = None
        self.last_cmd_t = time.time()
        self.last_route_len = None
        self.in_col = False

        self.create_subscription(PoseStamped, "/cctv_pose", self.pose_cb, 10)
        self.create_subscription(PoseStamped, "/goal_pose", self.goal_cb, 10)
        self.create_subscription(LaserScan, "/fused_scan", self.scan_cb, 10)
        self.create_subscription(Twist, "/cmd_vel", self.cmd_cb, 10)
        self.create_subscription(Path, "/planned_route", self.route_cb, 10)

        if not os.path.exists(CSV_PATH):
            with open(CSV_PATH, "w", newline="") as f:
                csv.writer(f).writerow([
                    "timestamp", "goal_x", "goal_y", "success",
                    "elapsed_s", "path_len_m", "opt_len_m", "ratio",
                    "stall_s", "near_collisions", "reroutes"
                ])
        self.get_logger().info(f"MetricsLogger ready -> {CSV_PATH}")

    def _finish(self, success: bool):
        if self.goal is None or self.start_t is None:
            return
        elapsed = time.time() - self.start_t
        ratio = (self.path_len / self.opt_len) if self.opt_len > 0.1 else 1.0
        row = [
            time.strftime("%Y-%m-%d %H:%M:%S"),
            f"{self.goal[0]:.2f}", f"{self.goal[1]:.2f}", int(success),
            f"{elapsed:.1f}", f"{self.path_len:.2f}", f"{self.opt_len:.2f}",
            f"{ratio:.2f}", f"{self.stall_s:.1f}", self.near_col, self.reroutes
        ]
        with open(CSV_PATH, "a", newline="") as f:
            csv.writer(f).writerow(row)
        self.get_logger().info(
            f"LOGGED success={success} t={elapsed:.1f}s len={self.path_len:.1f}m "
            f"(ratio={ratio:.2f}) stall={self.stall_s:.1f}s near_col={self.near_col} reroutes={self.reroutes}"
        )
        self.goal = None

    def goal_cb(self, msg: PoseStamped):
        if self.goal is not None:
            self._finish(False)
        self.goal = (msg.pose.position.x, msg.pose.position.y)
        self.start_t = time.time()
        self.path_len = 0.0
        self.stall_s = 0.0
        self.near_col = 0
        self.reroutes = 0
        self.last_route_len = None
        self.opt_len = (
            math.hypot(self.goal[0] - self.pose[0], self.goal[1] - self.pose[1])
            if self.pose else 0.0
        )
        self.get_logger().info(f"Tracking new goal ({self.goal[0]:.2f}, {self.goal[1]:.2f})")

    def pose_cb(self, msg: PoseStamped):
        p = (msg.pose.position.x, msg.pose.position.y)
        if self.goal is not None and self.last_pose is not None:
            step = math.hypot(p[0] - self.last_pose[0], p[1] - self.last_pose[1])
            if step < 1.5:
                self.path_len += step
        self.last_pose = p
        self.pose = p
        if self.goal is not None and math.hypot(p[0] - self.goal[0], p[1] - self.goal[1]) < 0.75:
            self._finish(True)

    def scan_cb(self, msg: LaserScan):
        if self.goal is None:
            return
        valid = [r for r in msg.ranges if msg.range_min < r < msg.range_max]
        min_r = min(valid) if valid else 9.9
        if min_r < 0.28 and not self.in_col:
            self.near_col += 1
            self.in_col = True
        elif min_r > 0.35:
            self.in_col = False

    def cmd_cb(self, msg: Twist):
        now = time.time()
        dt = min(now - self.last_cmd_t, 0.5)
        self.last_cmd_t = now
        if self.goal is not None and abs(msg.linear.x) < 0.04 and abs(msg.angular.z) < 0.10:
            self.stall_s += dt

    def route_cb(self, msg: Path):
        if self.goal is None or len(msg.poses) < 2:
            return
        pts = [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]
        rlen = sum(math.hypot(pts[i+1][0]-pts[i][0], pts[i+1][1]-pts[i][1]) for i in range(len(pts)-1))
        if self.last_route_len is not None and abs(rlen - self.last_route_len) > 2.5:
            self.reroutes += 1
        self.last_route_len = rlen

def main():
    rclpy.init()
    node = MetricsLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node._finish(False)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
