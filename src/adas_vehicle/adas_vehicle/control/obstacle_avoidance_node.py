#!/usr/bin/env python3
"""
Obstacle avoidance: reactive steering bias from the 2D LiDAR.

When something is inside the trigger distance in the driving corridor, the
node looks for free gaps in the forward hemisphere and steers toward the gap
that needs the smallest turn. It publishes a steering bias and an "active"
flag, which the vehicle controller uses while avoidance is engaged.
When the way is clear it also steers the car back to the lane centre line
(a virtual lane taken from odometry), unless that would turn it toward an
obstacle it has not passed yet.
"""
import math
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32
from tf2_msgs.msg import TFMessage

from adas_vehicle.control.corridor import nearest_in_corridor
from adas_vehicle.control.gap_selection import choose_target_angle
from adas_vehicle.control.lane_return import (
    direction_clear, lane_steering, speed_limit_for_heading)


class ObstacleAvoidanceNode(Node):

    def __init__(self):
        super().__init__('obstacle_avoidance_node')

        self.declare_parameter('trigger_distance_m', 3.5)
        self.declare_parameter('hemisphere_half_angle_deg', 70.0)
        self.declare_parameter('max_bias_rad', 0.4)
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('corridor_half_width_m', 0.2)
        self.declare_parameter('corridor_near_half_width_m', 0.125)
        self.declare_parameter('corridor_taper_range_m', 0.75)
        self.declare_parameter('free_distance_m', 4.5)
        self.declare_parameter('min_free_width_deg', 20.0)
        self.declare_parameter('edge_margin_deg', 12.0)
        # lane return (virtual lane from odometry; stand-in until camera LKA)
        self.declare_parameter('lane_return_enabled', True)
        self.declare_parameter('lane_y_m', 0.0)
        self.declare_parameter('wheelbase_m', 0.33)
        self.declare_parameter('lane_time_constant_s', 0.8)
        self.declare_parameter('lane_position_rate_per_s', 0.4)
        self.declare_parameter('lane_max_approach_rad', 0.35)
        self.declare_parameter('lane_max_steer_rad', 0.2)
        self.declare_parameter('lane_give_up_m', 5.0)
        self.declare_parameter('lane_veto_lookahead_m', 2.5)
        self.declare_parameter('lane_veto_margin_deg', 15.0)
        self.declare_parameter('odom_topic', '/odom')
        # Where the car's pose comes from for lane return: 'world' = Gazebo's
        # true pose (bridged world pose topic), 'odom' = wheel odometry. Wheel
        # odometry drifts from the real pose by a few degrees, so use 'world'.
        self.declare_parameter('pose_source', 'world')
        # Speed cap while the car points away from the lane (published for ACC)
        self.declare_parameter('speed_cap_enabled', True)
        self.declare_parameter('speed_cap_max_mps', 3.0)
        self.declare_parameter('speed_cap_min_mps', 1.0)
        self.declare_parameter('speed_cap_start_deg', 5.0)
        self.declare_parameter('speed_cap_full_deg', 20.0)
        self.declare_parameter(
            'world_pose_topic', '/world/adas_test_track/pose/info')
        self.declare_parameter('vehicle_name', 'adas_vehicle')

        self.trigger_distance = self.get_parameter('trigger_distance_m').value
        self.half_angle = math.radians(
            self.get_parameter('hemisphere_half_angle_deg').value)
        self.max_bias = self.get_parameter('max_bias_rad').value
        scan_topic = self.get_parameter('scan_topic').value
        self.corridor_half_width = self.get_parameter(
            'corridor_half_width_m').value
        self.corridor_near = self.get_parameter(
            'corridor_near_half_width_m').value
        self.corridor_taper = self.get_parameter(
            'corridor_taper_range_m').value
        self.free_distance = self.get_parameter('free_distance_m').value
        self.min_free_width = math.radians(
            self.get_parameter('min_free_width_deg').value)
        self.edge_margin = math.radians(
            self.get_parameter('edge_margin_deg').value)

        self.lane_enabled = self.get_parameter('lane_return_enabled').value
        self.lane_y = self.get_parameter('lane_y_m').value
        self.wheelbase = self.get_parameter('wheelbase_m').value
        self.lane_tc = self.get_parameter('lane_time_constant_s').value
        self.lane_rate = self.get_parameter('lane_position_rate_per_s').value
        self.lane_max_approach = self.get_parameter('lane_max_approach_rad').value
        self.lane_max_steer = self.get_parameter('lane_max_steer_rad').value
        self.lane_give_up = self.get_parameter('lane_give_up_m').value
        self.gave_up = False
        self.veto_lookahead = self.get_parameter('lane_veto_lookahead_m').value
        self.veto_margin = math.radians(
            self.get_parameter('lane_veto_margin_deg').value)
        odom_topic = self.get_parameter('odom_topic').value
        self.pose_source = self.get_parameter('pose_source').value
        self.cap_enabled = self.get_parameter('speed_cap_enabled').value
        self.cap_max = self.get_parameter('speed_cap_max_mps').value
        self.cap_min = self.get_parameter('speed_cap_min_mps').value
        self.cap_start = math.radians(
            self.get_parameter('speed_cap_start_deg').value)
        self.cap_full = math.radians(
            self.get_parameter('speed_cap_full_deg').value)
        world_pose_topic = self.get_parameter('world_pose_topic').value
        self.vehicle_name = self.get_parameter('vehicle_name').value

        self.prev_side = 0  # +1 left, -1 right, 0 none (avoids flip-flopping)
        # latest scan-derived state (updated at scan rate)
        self.avoid_engaged = False
        self.avoid_bias = 0.0
        self.scan_angles = []
        self.scan_raw = []
        self.scan_range_min = 0.08
        # latest odometry
        self.start_time = time.monotonic()
        self.have_pose = False
        self.pose_stamp = 0.0
        self.pose_y = 0.0
        self.yaw = 0.0
        self.speed = 0.0
        self.lane_mode = False

        self.bias_pub = self.create_publisher(
            Float32, '/adas/avoidance_steering_bias', 10)
        self.active_pub = self.create_publisher(
            Bool, '/adas/avoidance_active', 10)
        self.speed_limit_pub = self.create_publisher(
            Float32, '/adas/lane_speed_limit', 10)

        self.create_subscription(
            LaserScan, scan_topic, self._scan_callback, qos_profile_sensor_data)
        self.create_subscription(Odometry, odom_topic, self._odom_callback, 10)
        if self.pose_source == 'world':
            self.create_subscription(
                TFMessage, world_pose_topic, self._world_pose_callback, 10)
        self.create_timer(0.05, self._publish_loop)

        self.get_logger().info(
            f'Obstacle avoidance armed: trigger {self.trigger_distance} m, '
            f'hemisphere +/-{math.degrees(self.half_angle):.0f} deg, '
            f'max bias {self.max_bias} rad')

    def _scan_callback(self, msg: LaserScan):
        angles = []
        ranges = []      # free-space version: no return counts as max range
        raw = []         # raw ranges, for the corridor check
        angle = msg.angle_min
        for r in msg.ranges:
            if abs(angle) <= self.half_angle:
                angles.append(angle)
                raw.append(r)
                ranges.append(
                    r if msg.range_min <= r <= msg.range_max else msg.range_max)
            angle += msg.angle_increment

        self.scan_angles = angles
        self.scan_raw = raw
        self.scan_range_min = msg.range_min

        forward_min, _ = nearest_in_corridor(
            angles, raw, self.corridor_half_width, self.half_angle,
            msg.range_min, msg.range_max,
            self.corridor_near, self.corridor_taper)

        self.avoid_engaged = bool(angles) and forward_min <= self.trigger_distance
        self.avoid_bias = 0.0
        if not self.avoid_engaged:
            self.prev_side = 0
            return

        target = choose_target_angle(
            angles, ranges, self.free_distance, self.min_free_width,
            self.edge_margin, self.prev_side,
            inflate_half_width=self.corridor_half_width)

        if target is None:
            self.get_logger().warn(
                'No free gap wide enough; not steering',
                throttle_duration_sec=1.0)
            return

        if target != 0.0:
            self.prev_side = 1 if target > 0.0 else -1
        self.avoid_bias = max(-1.0, min(1.0, target / self.half_angle)) * self.max_bias

    @staticmethod
    def _yaw_of(q):
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def _odom_callback(self, msg: Odometry):
        v = msg.twist.twist.linear
        self.speed = math.hypot(v.x, v.y)
        if self.pose_source == 'odom':
            self.yaw = self._yaw_of(msg.pose.pose.orientation)
            self.pose_y = msg.pose.pose.position.y
            self.have_pose = True
            self.pose_stamp = time.monotonic()

    def _world_pose_callback(self, msg: TFMessage):
        for t in msg.transforms:
            if t.child_frame_id == self.vehicle_name:
                self.yaw = self._yaw_of(t.transform.rotation)
                self.pose_y = t.transform.translation.y
                self.have_pose = True
                self.pose_stamp = time.monotonic()
                return

    def _publish_loop(self):
        """Combine obstacle avoidance and lane return into one steering bias."""
        active = False
        bias = 0.0

        if self.avoid_engaged:
            # Obstacle in the corridor: steer around it.
            self.lane_mode = False
            active = True
            bias = self.avoid_bias
        elif self.lane_enabled and not (
                self.have_pose and time.monotonic() - self.pose_stamp < 1.0):
            self.lane_mode = False
            # stay quiet while the car is still being spawned
            if self.have_pose or time.monotonic() - self.start_time > 15.0:
                self.get_logger().warn(
                    f'Lane return off: no recent pose '
                    f'(source: {self.pose_source})',
                    throttle_duration_sec=2.0)
        elif self.lane_enabled:
            steer, direction, e, h = lane_steering(
                self.pose_y, self.yaw, self.speed, self.lane_y, self.wheelbase,
                self.lane_tc, self.lane_rate, self.lane_max_approach,
                self.lane_max_steer)
            if abs(e) > self.lane_give_up:
                # Far from the lane the virtual-lane reference is not trusted
                # (or the car left the track): drive straight, do not spiral.
                self.lane_mode = False
                if not self.gave_up:
                    self.gave_up = True
                    self.get_logger().warn(
                        f'Lane return off: {abs(e):.1f} m from lane centre')
            else:
                self.gave_up = False
                # hysteresis so the car does not chatter around the centre
                if not self.lane_mode and (abs(e) > 0.05 or abs(h) > 0.06):
                    self.lane_mode = True
                elif self.lane_mode and abs(e) < 0.02 and abs(h) < 0.02:
                    self.lane_mode = False
                if self.lane_mode and direction_clear(
                        self.scan_angles, self.scan_raw, steer,
                        self.veto_lookahead, self.corridor_half_width,
                        self.veto_margin, self.scan_range_min):
                    # do not turn toward something not yet passed
                    active = True
                    bias = steer

        self.active_pub.publish(Bool(data=bool(active)))
        self.bias_pub.publish(Float32(data=float(bias)))
        self.speed_limit_pub.publish(Float32(data=float(self._speed_limit())))

    def _speed_limit(self):
        """Speed cap for ACC: tighter the further the heading is off the lane.

        No cap (cap_max) when the cap is off, when there is no recent pose, or
        when lane return has given up (then there is nothing to recover to).
        """
        if (not self.cap_enabled or not self.lane_enabled or self.gave_up
                or not self.have_pose
                or time.monotonic() - self.pose_stamp >= 1.0):
            return 99.0
        heading_to_lane = math.atan2(math.sin(-self.yaw), math.cos(-self.yaw))
        return speed_limit_for_heading(
            heading_to_lane, self.cap_max, self.cap_min,
            self.cap_start, self.cap_full)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoidanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
