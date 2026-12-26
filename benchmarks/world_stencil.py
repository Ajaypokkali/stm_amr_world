#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray


class WorldStencilNode(Node):
    def __init__(self):
        super().__init__('world_stencil')
        self.pub = self.create_publisher(MarkerArray, '/world_stencil', 10)
        self.timer = self.create_timer(1.0, self.publish_stencil)
        self.get_logger().info('Publishing RViz-only floorplan stencil on /world_stencil (Nav2 cannot see this).')

    def make_marker(self, mid, mtype, x, y, sx, sy, rgba):
        m = Marker()
        m.header.frame_id = 'map'
        # Leaving header.stamp at 0 tells RViz2 to always render it with the latest TF transform
        m.ns = 'campus_stencil'
        m.id = mid
        m.type = mtype
        m.action = Marker.ADD
        m.pose.position.x = float(x)
        m.pose.position.y = float(y)
        m.pose.position.z = 0.02
        m.pose.orientation.w = 1.0
        m.scale.x = float(sx)
        m.scale.y = float(sy)
        m.scale.z = 0.04
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        return m

    def publish_stencil(self):
        arr = MarkerArray()
        # Exact coordinates from world_corridor_crowd.sdf: (type, x, y, sx, sy, (r, g, b, alpha))
        shapes = [
            # Outer perimeter walls (light grey)
            (Marker.CUBE, 14.0, -3.1, 32.4,  0.2, (0.85, 0.85, 0.85, 0.7)),
            (Marker.CUBE, 14.0, 19.1, 32.4,  0.2, (0.85, 0.85, 0.85, 0.7)),
            (Marker.CUBE, -2.1,  8.0,  0.2, 22.4, (0.85, 0.85, 0.85, 0.7)),
            (Marker.CUBE, 30.1,  8.0,  0.2, 22.4, (0.85, 0.85, 0.85, 0.7)),
            # Two main building blocks (translucent blue & terracotta)
            (Marker.CUBE,  8.0,  8.0,  8.0, 10.0, (0.35, 0.55, 0.75, 0.35)),
            (Marker.CUBE, 21.0,  8.0,  6.0, 10.0, (0.75, 0.42, 0.35, 0.35)),
            # 6 static obstacle blocks (translucent amber)
            (Marker.CUBE,  6.0, -1.6,  1.4,  0.9, (0.90, 0.55, 0.20, 0.45)),
            (Marker.CUBE, 10.5,  1.5,  1.1,  1.1, (0.90, 0.55, 0.20, 0.45)),
            (Marker.CUBE, 20.5, -1.4,  1.3,  1.0, (0.90, 0.55, 0.20, 0.45)),
            (Marker.CUBE, 15.0,  8.5,  1.5,  1.5, (0.25, 0.65, 0.40, 0.45)),
            (Marker.CUBE,  8.0, 14.3,  1.6,  1.0, (0.90, 0.55, 0.20, 0.45)),
            (Marker.CUBE, 27.0,  8.0,  1.3,  1.3, (0.90, 0.55, 0.20, 0.45)),
            # 4 architectural pillars (cylinders, diameter = 0.56 m)
            (Marker.CYLINDER, 12.6,  2.3, 0.56, 0.56, (0.9, 0.9, 0.9, 0.6)),
            (Marker.CYLINDER, 17.4,  2.3, 0.56, 0.56, (0.9, 0.9, 0.9, 0.6)),
            (Marker.CYLINDER, 12.6, 13.7, 0.56, 0.56, (0.9, 0.9, 0.9, 0.6)),
            (Marker.CYLINDER, 17.4, 13.7, 0.56, 0.56, (0.9, 0.9, 0.9, 0.6)),
        ]
        for idx, (mtype, x, y, sx, sy, rgba) in enumerate(shapes):
            arr.markers.append(self.make_marker(idx, mtype, x, y, sx, sy, rgba))
        self.pub.publish(arr)


def main():
    rclpy.init()
    node = WorldStencilNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
