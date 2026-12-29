#!/usr/bin/env python3
"""Log the ADAS run to adas_log.csv (and the terminal) twice a second.

Run in a second terminal while the simulation is running:
    source /opt/ros/humble/setup.bash && source ~/adas_ws/install/setup.bash
    python3 adas_logger.py
Stop with Ctrl+C. Columns: sim time, speed of simulation vs real time (rtf),
position, heading, speed, steering bias, avoidance active, ACC target,
distance to the nearest obstacle in the driving corridor.
"""
import csv
import math
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool, Float32


class Logger(Node):

    def __init__(self):
        super().__init__('adas_logger')
        self.s = dict(sim=0.0, x=0.0, y=0.0, yaw=0.0, v=0.0,
                      bias=0.0, active=0, acc=0.0, dist=0.0)
        self.create_subscription(Clock, '/clock', self._on_clock, 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(
            Float32, '/adas/avoidance_steering_bias',
            lambda m: self.s.update(bias=m.data), 10)
        self.create_subscription(
            Bool, '/adas/avoidance_active',
            lambda m: self.s.update(active=int(m.data)), 10)
        self.create_subscription(
            Float32, '/adas/acc_speed_cmd',
            lambda m: self.s.update(acc=m.data), 10)
        self.create_subscription(
            Float32, '/adas/obstacle_distance',
            lambda m: self.s.update(dist=m.data), 10)

        self.file = open('adas_log.csv', 'w', newline='')
        self.writer = csv.writer(self.file)
        header = ['sim_t', 'rtf', 'x', 'y', 'yaw_deg', 'speed',
                  'bias', 'active', 'acc_cmd', 'obst_dist']
        self.writer.writerow(header)
        print('  '.join(f'{h:>8}' for h in header))
        self.prev_wall = time.time()
        self.prev_sim = None
        self.create_timer(0.5, self._on_tick)

    def _on_clock(self, msg):
        self.s['sim'] = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _on_odom(self, msg):
        q = msg.pose.pose.orientation
        self.s['yaw'] = math.degrees(math.atan2(
            2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
        self.s['x'] = msg.pose.pose.position.x
        self.s['y'] = msg.pose.pose.position.y
        v = msg.twist.twist.linear
        self.s['v'] = math.hypot(v.x, v.y)

    def _on_tick(self):
        now = time.time()
        sim = self.s['sim']
        rtf = 0.0
        if self.prev_sim is not None and now > self.prev_wall:
            rtf = (sim - self.prev_sim) / (now - self.prev_wall)
        self.prev_wall, self.prev_sim = now, sim
        s = self.s
        row = [sim, rtf, s['x'], s['y'], s['yaw'], s['v'],
               s['bias'], s['active'], s['acc'], s['dist']]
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
