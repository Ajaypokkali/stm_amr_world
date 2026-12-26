#!/usr/bin/env python3
import math
import struct
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2


class RingToScanNode(Node):
    def __init__(self):
        super().__init__('ring_to_scan')

        # Exact 195-deg front-arc mounting offsets (x, y, yaw_rad) matching guide_bot.urdf.xacro
        self.tof_mounts = {
            0: (0.195 * math.cos(0.5236),  0.195 * math.sin(0.5236),  0.5236),
            1: (0.195 * math.cos(-0.5236), 0.195 * math.sin(-0.5236), -0.5236),
            2: (0.195 * math.cos(0.9948),  0.195 * math.sin(0.9948),  0.9948),
            3: (0.195 * math.cos(-0.9948), 0.195 * math.sin(-0.9948), -0.9948),
            4: (0.195 * math.cos(1.4835),  0.195 * math.sin(1.4835),  1.4835),
            5: (0.195 * math.cos(-1.4835), 0.195 * math.sin(-1.4835), -1.4835),
        }
        self.us_mounts = {
            'front': (0.195 * math.cos(0.0),     0.195 * math.sin(0.0),     0.0),
            'left':  (0.195 * math.cos(0.7854),  0.195 * math.sin(0.7854),  0.7854),
            'right': (0.195 * math.cos(-0.7854), 0.195 * math.sin(-0.7854), -0.7854),
        }
        # B-CAMS-IMX VL53L5CX mount: x=0.185 m, y=0.0 m, z=0.20 m, yaw=0.0 rad
        self.bcams_x = 0.185
        self.bcams_y = 0.0

        # Latest sensor hits stored as lists of (x_base, y_base) points
        self.latest_points = {}

        # 1. Subscribe to B-CAMS-IMX VL53L5CX 8x8 PointCloud2
        self.create_subscription(
            PointCloud2, '/bcams/tof_8x8/points', self.bcams_cb, qos_profile_sensor_data
        )

        # 2. Subscribe to 6x VL53L0X LaserScans
        for idx, mount in self.tof_mounts.items():
            self.create_subscription(
                LaserScan,
                f'/tof/sensor_{idx}',
                lambda msg, key=f'tof_{idx}', m=mount: self.scan_cb(msg, key, m),
                qos_profile_sensor_data,
            )

        # 3. Subscribe to 3x Ultrasonic LaserScans
        for name, mount in self.us_mounts.items():
            self.create_subscription(
                LaserScan,
                f'/ultrasonic/{name}',
                lambda msg, key=f'us_{name}', m=mount: self.scan_cb(msg, key, m),
                qos_profile_sensor_data,
            )

        # Publish fused 360-deg LaserScan at 15 Hz
        self.pub = self.create_publisher(LaserScan, '/fused_scan', 10)
        self.timer = self.create_timer(1.0 / 15.0, self.publish_fused_scan)
        self.get_logger().info('ring_to_scan started (195-deg front-arc synced to URDF) -> /fused_scan')

    def bcams_cb(self, msg: PointCloud2):
        # Find byte offsets for x, y, z fields in the PointCloud2 binary buffer
        offsets = {f.name: f.offset for f in msg.fields}
        if not {'x', 'y', 'z'}.issubset(offsets):
            return
        ox, oy, oz = offsets['x'], offsets['y'], offsets['z']
        pts = []
        data = msg.data
        step = msg.point_step
        for i in range(0, len(data), step):
            x = struct.unpack_from('<f', data, i + ox)[0]
            y = struct.unpack_from('<f', data, i + oy)[0]
            z = struct.unpack_from('<f', data, i + oz)[0]
            if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
                continue
            # Ignore floor hits (sensor is at z=0.20 m, so z < -0.13 m is < 7 cm off the floor)
            if z < -0.13 or x < 0.02 or x > 3.5:
                continue
            pts.append((x + self.bcams_x, y + self.bcams_y))
        self.latest_points['bcams_tof'] = pts

    def scan_cb(self, msg: LaserScan, key: str, mount):
        mx, my, myaw = mount
        pts = []
        angle = msg.angle_min
        for r in msg.ranges:
            if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                # Convert sensor-local polar (r, angle) into base_link Cartesian (x, y)
                world_angle = myaw + angle
                px = mx + r * math.cos(world_angle)
                py = my + r * math.sin(world_angle)
                pts.append((px, py))
            angle += msg.angle_increment
        self.latest_points[key] = pts

    def publish_fused_scan(self):
        num_bins = 360
        ranges = [float('inf')] * num_bins

        # Bin every obstacle point into 1-degree slices around base_link, keeping the closest hit
        for pts in self.latest_points.values():
            for px, py in pts:
                dist = math.hypot(px, py)
                if dist < 0.05 or dist > 4.2:
                    continue
                theta = math.atan2(py, px)  # -pi to +pi
                bin_idx = int((theta + math.pi) / (2.0 * math.pi) * num_bins) % num_bins
                if dist < ranges[bin_idx]:
                    ranges[bin_idx] = dist

        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = 'base_link'
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = (2.0 * math.pi) / num_bins
        scan.range_min = 0.05
        scan.range_max = 4.2
        scan.ranges = ranges
        self.pub.publish(scan)


def main():
    rclpy.init()
    node = RingToScanNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
