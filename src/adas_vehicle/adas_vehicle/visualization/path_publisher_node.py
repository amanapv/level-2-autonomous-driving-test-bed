#!/usr/bin/env python3
"""Publish the car's driven route as nav_msgs/Path so RViz can draw it.

Two paths are published, both in the 'odom' frame:
  /adas/path_odom  - from wheel odometry (/odom); drifts over time
  /adas/path_true  - from Gazebo's true pose (bridged pose/info)
Showing both in different colours makes odometry drift easy to see.
"""
from collections import deque
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from tf2_msgs.msg import TFMessage


class PathPublisherNode(Node):
    def __init__(self):
        super().__init__('path_publisher_node')
        self.declare_parameter('frame_id', 'odom')
        self.declare_parameter('min_step_m', 0.05)
        self.declare_parameter('max_points', 3000)
        self.declare_parameter('world_pose_topic',
                               '/world/adas_test_track/pose/info')
        self.declare_parameter('vehicle_name', 'adas_vehicle')

        self.frame_id = self.get_parameter('frame_id').value
        self.min_step = float(self.get_parameter('min_step_m').value)
        max_points = int(self.get_parameter('max_points').value)
        self.vehicle_name = self.get_parameter('vehicle_name').value

        self.odom_poses = deque(maxlen=max_points)
        self.true_poses = deque(maxlen=max_points)

        self.pub_odom = self.create_publisher(Path, '/adas/path_odom', 10)
        self.pub_true = self.create_publisher(Path, '/adas/path_true', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(
            TFMessage, self.get_parameter('world_pose_topic').value,
            self.on_true, 10)

    def _append(self, poses, pub, x, y, qz, qw):
        if poses:
            last = poses[-1].pose.position
            if math.hypot(x - last.x, y - last.y) < self.min_step:
                return
        ps = PoseStamped()
        ps.header.frame_id = self.frame_id
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x = x
        ps.pose.position.y = y
        ps.pose.orientation.z = qz
        ps.pose.orientation.w = qw
        poses.append(ps)
        path = Path()
        path.header = ps.header
        path.poses = list(poses)
        pub.publish(path)

    def on_odom(self, msg):
        p = msg.pose.pose
        self._append(self.odom_poses, self.pub_odom,
                     p.position.x, p.position.y,
                     p.orientation.z, p.orientation.w)

    def on_true(self, msg):
        for t in msg.transforms:
            if t.child_frame_id == self.vehicle_name:
                tr = t.transform
                self._append(self.true_poses, self.pub_true,
                             tr.translation.x, tr.translation.y,
                             tr.rotation.z, tr.rotation.w)
                return


def main(args=None):
    rclpy.init(args=args)
    node = PathPublisherNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
