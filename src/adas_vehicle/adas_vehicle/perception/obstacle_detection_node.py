#!/usr/bin/env python3
"""
Obstacle detection from the simulated 2D LiDAR.

Publishes the nearest obstacle inside the vehicle's driving corridor (a strip
as wide as the car plus a margin) and raises a flag when it is inside the
safety distance. Objects off to the side do not count, so ACC only reacts to
what is actually in the car's path.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32

from adas_vehicle.control.corridor import nearest_in_corridor


class ObstacleDetectionNode(Node):

    def __init__(self):
        super().__init__('obstacle_detection_node')

        self.declare_parameter('forward_half_angle_deg', 60.0)
        self.declare_parameter('corridor_half_width_m', 0.2)
        self.declare_parameter('corridor_near_half_width_m', 0.125)
        self.declare_parameter('corridor_taper_range_m', 0.75)
        self.declare_parameter('safety_distance_m', 1.2)
        self.declare_parameter('scan_topic', '/scan')

        self.forward_half_angle = math.radians(
            self.get_parameter('forward_half_angle_deg').value)
        self.corridor_half_width = self.get_parameter(
            'corridor_half_width_m').value
        self.corridor_near = self.get_parameter(
            'corridor_near_half_width_m').value
        self.corridor_taper = self.get_parameter(
            'corridor_taper_range_m').value
        self.safety_distance = self.get_parameter('safety_distance_m').value
        scan_topic = self.get_parameter('scan_topic').value

        self.distance_pub = self.create_publisher(
            Float32, '/adas/obstacle_distance', 10)
        self.angle_pub = self.create_publisher(
            Float32, '/adas/obstacle_angle', 10)
        self.detected_pub = self.create_publisher(
            Bool, '/adas/obstacle_detected', 10)

        self.create_subscription(
            LaserScan, scan_topic, self._scan_callback,
            qos_profile_sensor_data)

        self.get_logger().info(
            f'Obstacle detection: corridor +/-{self.corridor_half_width} m, '
            f'safety distance {self.safety_distance} m')

    def _scan_callback(self, msg: LaserScan):
        angles = [msg.angle_min + i * msg.angle_increment
                  for i in range(len(msg.ranges))]
        best, best_angle = nearest_in_corridor(
            angles, msg.ranges, self.corridor_half_width,
            self.forward_half_angle, msg.range_min, msg.range_max,
            self.corridor_near, self.corridor_taper)

        if math.isinf(best):
            # nothing in the corridor within sensor range
            self.distance_pub.publish(Float32(data=float(msg.range_max)))
            self.angle_pub.publish(Float32(data=0.0))
            self.detected_pub.publish(Bool(data=False))
            return

        self.distance_pub.publish(Float32(data=float(best)))
        self.angle_pub.publish(Float32(data=float(best_angle)))
        self.detected_pub.publish(Bool(data=best <= self.safety_distance))


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
