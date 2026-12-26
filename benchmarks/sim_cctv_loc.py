#!/usr/bin/env python3
import math
import subprocess
import threading
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class SimCCTVLocNode(Node):
    def __init__(self):
        super().__init__('sim_cctv_loc')
        self.tf_broadcaster = TransformBroadcaster(self)
        self.pub_pose = self.create_publisher(PoseStamped, '/cctv_pose', 10)

        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0
        self.has_odom = False

        self.lock = threading.Lock()
        self.gt_x = 0.0
        self.gt_y = 0.0
        self.gt_yaw = 0.0
        self.has_gt = False
        self.locked_logged = False
        self.last_log_t = 0.0

        self.gz_proc = subprocess.Popen(
            ['gz', 'topic', '-e', '-t', '/world/corridor_crowd_world/dynamic_pose/info'],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            bufsize=1,
        )
        self.reader_thread = threading.Thread(target=self._read_gz_poses, daemon=True)
        self.reader_thread.start()

        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_timer(1.0 / 15.0, self.publish_correction)
        self.get_logger().info("sim_cctv_loc started: reading 'guide_bot' directly from Gazebo dynamic_pose...")

    def _read_gz_poses(self):
        depth = 0
        in_pose = False
        pose_depth = 0
        is_target = False
        section = None
        px = py = 0.0
        ox = oy = oz = 0.0
        ow = None

        for raw in self.gz_proc.stdout:
            line = raw.strip()
            if not line:
                continue

            opens = line.count('{')
            closes = line.count('}')
            depth += opens

            if not in_pose and line == 'pose {':
                in_pose = True
                pose_depth = depth
                is_target = False
                section = None
                px = py = 0.0
                ox = oy = oz = 0.0
                ow = None
            elif in_pose:
                if line == 'name: "guide_bot"':
                    is_target = True
                elif is_target:
                    if line == 'position {':
                        section = 'pos'
                    elif line == 'orientation {':
                        section = 'ori'
                    elif section == 'pos':
                        if line.startswith('x:'):
                            px = float(line.split(':', 1)[1])
                        elif line.startswith('y:'):
                            py = float(line.split(':', 1)[1])
                    elif section == 'ori':
                        if line.startswith('x:'):
                            ox = float(line.split(':', 1)[1])
                        elif line.startswith('y:'):
                            oy = float(line.split(':', 1)[1])
                        elif line.startswith('z:'):
                            oz = float(line.split(':', 1)[1])
                        elif line.startswith('w:'):
                            ow = float(line.split(':', 1)[1])

            depth -= closes
            if in_pose:
                if section is not None and depth == pose_depth:
                    section = None
                if depth < pose_depth:
                    if is_target:
                        w_val = ow if ow is not None else (1.0 if (ox == 0.0 and oy == 0.0 and oz == 0.0) else 0.0)
                        yaw = quat_to_yaw(ox, oy, oz, w_val)
                        with self.lock:
                            self.gt_x = px
                            self.gt_y = py
                            self.gt_yaw = yaw
                            self.has_gt = True
                    in_pose = False
                    is_target = False
                    section = None

    def odom_cb(self, msg: Odometry):
        self.odom_x = msg.pose.pose.position.x
        self.odom_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.odom_yaw = quat_to_yaw(q.x, q.y, q.z, q.w)
        self.has_odom = True

    def publish_correction(self):
        with self.lock:
            if not (self.has_gt and self.has_odom):
                return
            gt_x, gt_y, gt_yaw = self.gt_x, self.gt_y, self.gt_yaw

        now_msg = self.get_clock().now().to_msg()
        now_s = now_msg.sec + now_msg.nanosec * 1e-9

        # Exact 2D correction: T_map_odom = T_map_base * inv(T_odom_base)
        dyaw = wrap_angle(gt_yaw - self.odom_yaw)
        c, s = math.cos(dyaw), math.sin(dyaw)
        tx = gt_x - (self.odom_x * c - self.odom_y * s)
        ty = gt_y - (self.odom_x * s + self.odom_y * c)

        tf_msg = TransformStamped()
        tf_msg.header.stamp = now_msg
        tf_msg.header.frame_id = 'map'
        tf_msg.child_frame_id = 'odom'
        tf_msg.transform.translation.x = tx
        tf_msg.transform.translation.y = ty
        tf_msg.transform.translation.z = 0.0
        tf_msg.transform.rotation.x = 0.0
        tf_msg.transform.rotation.y = 0.0
        tf_msg.transform.rotation.z = math.sin(dyaw * 0.5)
        tf_msg.transform.rotation.w = math.cos(dyaw * 0.5)
        self.tf_broadcaster.sendTransform(tf_msg)

        pose_msg = PoseStamped()
        pose_msg.header.stamp = now_msg
        pose_msg.header.frame_id = 'map'
        pose_msg.pose.position.x = gt_x
        pose_msg.pose.position.y = gt_y
        pose_msg.pose.position.z = 0.0
        pose_msg.pose.orientation.x = 0.0
        pose_msg.pose.orientation.y = 0.0
        pose_msg.pose.orientation.z = math.sin(gt_yaw * 0.5)
        pose_msg.pose.orientation.w = math.cos(gt_yaw * 0.5)
        self.pub_pose.publish(pose_msg)

        if not self.locked_logged:
            self.locked_logged = True
            self.get_logger().info(
                f"CCTV LOCKED: gt=({gt_x:.2f}, {gt_y:.2f}, {math.degrees(gt_yaw):+.0f}deg) "
                f"| odom=({self.odom_x:.2f}, {self.odom_y:.2f}, {math.degrees(self.odom_yaw):+.0f}deg) "
                f"| corr=({tx:+.2f}, {ty:+.2f}, {math.degrees(dyaw):+.0f}deg)"
            )
        elif now_s - self.last_log_t >= 3.0:
            self.last_log_t = now_s
            if math.hypot(tx - 0.5, ty) > 0.10 or abs(math.degrees(dyaw)) > 3.0:
                self.get_logger().info(
                    f"CCTV correcting wheel drift: shift=({tx:+.2f}, {ty:+.2f})m yaw={math.degrees(dyaw):+.1f}deg"
                )

    def destroy_node(self):
        if self.gz_proc and self.gz_proc.poll() is None:
            self.gz_proc.terminate()
        super().destroy_node()


def main():
    rclpy.init()
    node = SimCCTVLocNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
