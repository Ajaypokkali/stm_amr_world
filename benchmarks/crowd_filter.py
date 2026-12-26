#!/usr/bin/env python3
from collections import deque
import math
import struct
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import PointCloud2


class CrowdFilterNode(Node):
    def __init__(self):
        super().__init__('crowd_filter')

        # Tuning parameters (portable directly to C on STM32N6)
        self.yield_range_m = 1.9         # Watch for crossers within 1.9 m ahead
        self.window_sec = 0.35           # Compare over 0.35 s to ignore single-frame noise
        self.min_lateral_move = 0.25     # Must shift >= 25 cm sideways (real human, not box jitter)
        self.yield_hold_sec = 0.7        # Brief pause after crosser clears

        self.history = deque()           # Stores (timestamp, mean_y) samples
        self.yield_until = 0.0
        self.is_yielding = False
        self.last_wz = 0.0

        self.create_subscription(
            PointCloud2, '/bcams/tof_8x8/points', self.tof_cb, qos_profile_sensor_data
        )
        self.create_subscription(Twist, '/cmd_vel_raw', self.cmd_cb, 10)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.get_logger().info('crowd_filter started (noise-immune 0.35 s window).')

    def tof_cb(self, msg: PointCloud2):
        # Ignore ToF shift while the robot itself is turning (turning makes static boxes appear to move sideways)
        if abs(self.last_wz) > 0.20:
            self.history.clear()
            return

        offsets = {f.name: f.offset for f in msg.fields}
        if not {'x', 'y', 'z'}.issubset(offsets):
            return
        ox, oy, oz = offsets['x'], offsets['y'], offsets['z']
        data, step = msg.data, msg.point_step

        close_y = []
        for i in range(0, len(data), step):
            x = struct.unpack_from('<f', data, i + ox)[0]
            y = struct.unpack_from('<f', data, i + oy)[0]
            z = struct.unpack_from('<f', data, i + oz)[0]
            if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
                if 0.25 < x < self.yield_range_m and z >= -0.13:
                    close_y.append(y)

        now = self.get_clock().now().nanoseconds * 1e-9
        if not close_y:
            self.history.clear()
            return

        curr_y = sum(close_y) / len(close_y)
        self.history.append((now, curr_y))

        # Drop samples older than the sliding window
        while len(self.history) > 1 and (now - self.history[0][0]) > self.window_sec:
            self.history.popleft()

        # Check net sideways travel over the window
        oldest_t, oldest_y = self.history[0]
        dt = now - oldest_t
        if dt >= 0.20 and abs(curr_y - oldest_y) >= self.min_lateral_move:
            self.yield_until = now + self.yield_hold_sec

    def cmd_cb(self, msg: Twist):
        self.last_wz = msg.angular.z
        now = self.get_clock().now().nanoseconds * 1e-9
        if now < self.yield_until:
            if not self.is_yielding:
                self.get_logger().info('Perpendicular crosser detected -> yielding straight.')
                self.is_yielding = True
            self.pub.publish(Twist())
        else:
            if self.is_yielding:
                self.get_logger().info('Path clear -> resuming navigation.')
                self.is_yielding = False
            self.pub.publish(msg)


def main():
    rclpy.init()
    node = CrowdFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
