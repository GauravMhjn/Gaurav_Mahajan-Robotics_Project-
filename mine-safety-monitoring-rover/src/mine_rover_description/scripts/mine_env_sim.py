#!/usr/bin/env python3
"""Simulated MQ gas / temperature / humidity sensors for the mine rover.

Readings depend on the rover position (from /odom). Replace this node with real
sensor drivers on the physical robot, keeping the same topic names.
"""
import math
import random

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import RelativeHumidity, Temperature
from std_msgs.msg import Bool, Float32

# (x, y, peak_ppm, spread_sigma_m) - match gas_zone_1 / gas_zone_2 in the world
GAS_SOURCES = [(8.0, 0.3, 450.0, 1.2), (17.0, -0.4, 900.0, 1.4)]
GAS_BASELINE_PPM = 5.0
GAS_ALARM_PPM = 300.0
TEMP_ALARM_C = 40.0


class MineEnvSim(Node):

    def __init__(self):
        super().__init__('mine_env_sim')
        self.x = 0.0
        self.y = 0.0
        self.create_subscription(Odometry, 'odom', self.odom_cb, 10)
        self.gas_pub = self.create_publisher(Float32, 'gas/ppm', 10)
        self.temp_pub = self.create_publisher(
            Temperature, 'env/temperature', 10
        )
        self.hum_pub = self.create_publisher(
            RelativeHumidity, 'env/humidity', 10
        )
        self.alarm_pub = self.create_publisher(Bool, 'safety/alarm', 10)
        self.create_timer(0.5, self.update)  # 2 Hz

    def odom_cb(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

    def update(self):
        gas = GAS_BASELINE_PPM
        for sx, sy, peak, sigma in GAS_SOURCES:
            d2 = (self.x - sx) ** 2 + (self.y - sy) ** 2
            gas += peak * math.exp(-d2 / (2.0 * sigma**2))

        gas = max(0.0, gas + random.gauss(0.0, 2.0))
        temp = 28.0 + 0.5 * max(0.0, self.x) + random.gauss(0.0, 0.1)
        hum = min(
            98.0, 55.0 + 1.5 * max(0.0, self.x) + random.gauss(0.0, 0.3)
        )

        now = self.get_clock().now().to_msg()

        g = Float32()
        g.data = float(gas)
        self.gas_pub.publish(g)

        t = Temperature()
        t.header.stamp = now
        t.header.frame_id = 'temp_hum_sensor_link'
        t.temperature = float(temp)
        self.temp_pub.publish(t)

        h = RelativeHumidity()
        h.header.stamp = now
        h.header.frame_id = 'temp_hum_sensor_link'
        h.relative_humidity = float(hum) / 100.0  # 0..1 per ROS convention
        self.hum_pub.publish(h)

        a = Bool()
        a.data = bool(gas > GAS_ALARM_PPM or temp > TEMP_ALARM_C)
        self.alarm_pub.publish(a)


def main():
    rclpy.init()
    node = MineEnvSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
