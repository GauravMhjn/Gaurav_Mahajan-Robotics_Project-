#!/usr/bin/env python3
"""Safety filter between every velocity source and the rover.

teleop / Nav2 / target_follower  ->  /cmd_vel  ->  [this node]  ->  /cmd_vel_safe  ->  Gazebo (or motors)

- Forward motion slows down inside slow_distance and stops inside stop_distance
  (LiDAR front sector + front ultrasonic). Reverse stops if something is behind.
- Turning on the spot is always allowed, so the rover can turn away from a wall.
- Optional: forward motion blocked while /safety/alarm is true (gas / temperature).
- Watchdog: if no command arrives for cmd_timeout seconds, the rover is stopped
  (Gazebo DiffDrive and real motor drivers keep the LAST command forever).
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String


def sector_min(scan, center, half_width):
    """Smallest valid range inside [center - half_width, center + half_width]."""
    best = math.inf
    angle = scan.angle_min
    for r in scan.ranges:
        diff = math.atan2(math.sin(angle - center), math.cos(angle - center))
        if abs(diff) <= half_width and math.isfinite(r) and scan.range_min < r < scan.range_max:
            best = min(best, r)
        angle += scan.angle_increment
    return best


class SafetyFilter(Node):
    def __init__(self):
        super().__init__('safety_filter')
        # LiDAR is 0.23 m behind the robot nose and 0.32 m in front of the tail
        self.stop_distance = self.declare_parameter('stop_distance', 0.50).value
        self.slow_distance = self.declare_parameter('slow_distance', 1.00).value
        self.rear_stop_distance = self.declare_parameter('rear_stop_distance', 0.50).value
        self.front_half_angle = self.declare_parameter('front_half_angle', 0.6).value
        self.ultrasonic_stop = self.declare_parameter('ultrasonic_stop', 0.25).value
        self.cmd_timeout = self.declare_parameter('cmd_timeout', 1.0).value
        self.block_on_alarm = self.declare_parameter('block_forward_on_alarm', False).value

        self.front = math.inf
        self.rear = math.inf
        self.front_us = math.inf
        self.alarm = False
        self.last_cmd_time = None
        self.idle = True
        self.status = 'WAITING FOR COMMANDS'

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel_safe', 10)
        self.status_pub = self.create_publisher(String, 'safety/status', 10)
        self.create_subscription(Twist, 'cmd_vel', self.cmd_cb, 10)
        self.create_subscription(LaserScan, 'scan', self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'ultrasonic/front', self.us_cb, qos_profile_sensor_data)
        self.create_subscription(Bool, 'safety/alarm', self.alarm_cb, 10)
        self.create_timer(0.1, self.watchdog)
        self.create_timer(0.5, self.publish_status)
        self.get_logger().info(
            f'Safety filter: stop {self.stop_distance} m, slow {self.slow_distance} m, '
            f'block_forward_on_alarm={self.block_on_alarm}')

    def scan_cb(self, scan):
        self.front = sector_min(scan, 0.0, self.front_half_angle)
        self.rear = sector_min(scan, math.pi, self.front_half_angle)

    def us_cb(self, scan):
        self.front_us = sector_min(scan, 0.0, math.pi)

    def alarm_cb(self, msg):
        self.alarm = msg.data

    def cmd_cb(self, msg):
        self.last_cmd_time = self.get_clock().now()
        self.idle = False
        out = Twist()
        out.angular.z = msg.angular.z
        vx = msg.linear.x
        status = 'OK'

        if vx > 0.0:
            if self.block_on_alarm and self.alarm:
                vx, status = 0.0, 'BLOCKED: gas/temperature alarm (reverse or turn only)'
            elif self.front < self.stop_distance or self.front_us < self.ultrasonic_stop:
                vx, status = 0.0, f'STOP: obstacle ahead {min(self.front, self.front_us):.2f} m'
            elif self.front < self.slow_distance:
                scale = (self.front - self.stop_distance) / (self.slow_distance - self.stop_distance)
                vx *= max(0.2, scale)
                status = f'SLOW: obstacle ahead {self.front:.2f} m'
        elif vx < 0.0 and self.rear < self.rear_stop_distance:
            vx, status = 0.0, f'STOP: obstacle behind {self.rear:.2f} m'

        out.linear.x = vx
        self.status = status
        self.cmd_pub.publish(out)

    def watchdog(self):
        if self.idle or self.last_cmd_time is None or self.cmd_timeout <= 0.0:
            return
        age = (self.get_clock().now() - self.last_cmd_time).nanoseconds * 1e-9
        if age > self.cmd_timeout:
            self.cmd_pub.publish(Twist())
            self.idle = True
            self.status = 'IDLE: no command, rover stopped (watchdog)'

    def publish_status(self):
        self.status_pub.publish(String(data=self.status))


def main():
    rclpy.init()
    node = SafetyFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

