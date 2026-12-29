#!/usr/bin/env python3
"""Log /odom next to Gazebo's TRUE pose of the vehicle, twice a second.

Needs the world pose topic bridged. In another terminal, after the launch:
    ros2 run ros_gz_bridge parameter_bridge \
      '/world/adas_test_track/pose/info@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V'
Then:
    cd ~/adas_ws && python3 adas_logger_truth.py
Writes adas_log_truth.csv. 'err_y' = odom y minus true y (m).
"""
import csv
import math
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool, Float32
from tf2_msgs.msg import TFMessage

VEHICLE = 'adas_vehicle'
POSE_TOPIC = '/world/adas_test_track/pose/info'


def yaw_of(q):
    return math.degrees(math.atan2(
        2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))


def find_pose(transforms, name):
    """Return (x, y, yaw_deg) of the transform whose child frame is `name`."""
    for t in transforms:
        if t.child_frame_id == name:
            return (t.transform.translation.x, t.transform.translation.y,
                    yaw_of(t.transform.rotation))
    return None


class Logger(Node):

    def __init__(self):
        super().__init__('adas_logger_truth')
        self.s = dict(sim=0.0, ox=0.0, oy=0.0, oyaw=0.0, v=0.0, bias=0.0,
                      active=0, dist=0.0, tx=math.nan, ty=math.nan,
                      tyaw=math.nan)
        self.warned = False
        self.create_subscription(Clock, '/clock', self._on_clock, 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(TFMessage, POSE_TOPIC, self._on_truth, 10)
        self.create_subscription(
            Float32, '/adas/avoidance_steering_bias',
            lambda m: self.s.update(bias=m.data), 10)
        self.create_subscription(
            Bool, '/adas/avoidance_active',
            lambda m: self.s.update(active=int(m.data)), 10)
        self.create_subscription(
            Float32, '/adas/obstacle_distance',
            lambda m: self.s.update(dist=m.data), 10)

        self.file = open('adas_log_truth.csv', 'w', newline='')
        self.writer = csv.writer(self.file)
        self.header = ['sim_t', 'odom_x', 'odom_y', 'odom_yaw', 'true_x',
                       'true_y', 'true_yaw', 'err_y', 'speed', 'bias',
                       'active', 'obst_dist']
        self.writer.writerow(self.header)
        print('  '.join(f'{h:>8}' for h in self.header))
        self.create_timer(0.5, self._on_tick)

    def _on_clock(self, msg):
        self.s['sim'] = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _on_odom(self, msg):
        p = msg.pose.pose
        self.s.update(ox=p.position.x, oy=p.position.y,
                      oyaw=yaw_of(p.orientation))
        v = msg.twist.twist.linear
        self.s['v'] = math.hypot(v.x, v.y)

    def _on_truth(self, msg):
        found = find_pose(msg.transforms, VEHICLE)
        if found is None:
            if not self.warned:
                self.warned = True
                names = sorted({t.child_frame_id for t in msg.transforms})
                print(f'!! no "{VEHICLE}" in pose topic. Names seen: {names[:15]}')
            return
        self.s.update(tx=found[0], ty=found[1], tyaw=found[2])

    def _on_tick(self):
        s = self.s
        row = [s['sim'], s['ox'], s['oy'], s['oyaw'], s['tx'], s['ty'],
               s['tyaw'], s['oy'] - s['ty'], s['v'], s['bias'], s['active'],
               s['dist']]
        row = [round(v, 3) if isinstance(v, float) else v for v in row]
        self.writer.writerow(row)
        self.file.flush()
        print('  '.join(f'{v:>8}' for v in row))


def main():
    rclpy.init()
    node = Logger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.file.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
