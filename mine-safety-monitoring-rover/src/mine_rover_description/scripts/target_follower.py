#!/usr/bin/env python3
"""Move the rover to the detected target and stop at a safe distance.

mode:=servo  Visual servoing: turn to centre the target, drive until 'standoff'
             metres away. Publishes /cmd_vel (goes through safety_filter).
mode:=nav2   Sends a Nav2 NavigateToPose goal 'standoff' metres in front of the
             target (map frame). Nav2 plans around rocks; needs a map + Nav2.
"""
import math

import rclpy
import tf2_ros
from geometry_msgs.msg import PointStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String


def clamp(value, limit):
    return max(-limit, min(limit, value))


class TargetFollower(Node):
    def __init__(self):
        super().__init__('target_follower')
        self.mode = self.declare_parameter('mode', 'servo').value
        self.standoff = self.declare_parameter('standoff', 1.0).value
        self.max_linear = self.declare_parameter('max_linear', 0.25).value
        self.max_angular = self.declare_parameter('max_angular', 0.6).value
        self.k_linear = self.declare_parameter('k_linear', 0.5).value
        self.k_angular = self.declare_parameter('k_angular', 1.5).value
        self.lost_timeout = self.declare_parameter('lost_timeout', 1.5).value
        self.search_spin = self.declare_parameter('search_spin', False).value
        self.goal_update_dist = self.declare_parameter('goal_update_dist', 0.5).value
        self.robot_frame = self.declare_parameter('robot_frame', 'base_footprint').value

        self.rel = None
        self.rel_time = None
        self.stopped = True
        self.reached = False
        self.goal_target = None
        self.goal_active = False

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.status_pub = self.create_publisher(String, 'target/status', 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        if self.mode == 'nav2':
            self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
            self.create_subscription(PointStamped, 'target/position', self.position_cb, 10)
        else:
            self.create_subscription(PointStamped, 'target/relative', self.relative_cb, 10)
            self.create_timer(0.1, self.servo_loop)
        self.get_logger().info(f'Target follower: mode={self.mode}, standoff={self.standoff} m')

    def status(self, text):
        self.status_pub.publish(String(data=text))

    # ---------------- servo mode ----------------
    def relative_cb(self, msg):
        self.rel = (msg.point.x, msg.point.y)
        self.rel_time = self.get_clock().now()

    def servo_loop(self):
        now = self.get_clock().now()
        lost = self.rel_time is None or (now - self.rel_time).nanoseconds * 1e-9 > self.lost_timeout
        if lost:
            if self.search_spin and not self.reached:
                cmd = Twist()
                cmd.angular.z = 0.3
                self.cmd_pub.publish(cmd)
                self.stopped = False
                self.status('SEARCHING: turning to find target')
            elif not self.stopped:
                self.cmd_pub.publish(Twist())
                self.stopped = True
                self.status('TARGET LOST: stopped')
            return

        x, y = self.rel
        dist = math.hypot(x, y)
        angle = math.atan2(y, x)
        cmd = Twist()
        cmd.angular.z = clamp(self.k_angular * angle, self.max_angular)
        if dist > self.standoff and abs(angle) < 0.35:
            cmd.linear.x = min(self.max_linear, self.k_linear * (dist - self.standoff))
        if dist <= self.standoff and abs(angle) < 0.1:
            cmd = Twist()
            if not self.reached:
                self.get_logger().info(f'Target reached ({dist:.2f} m)')
            self.reached = True
            self.status(f'REACHED: {dist:.2f} m from target')
        else:
            self.reached = False
            self.status(f'APPROACHING: {dist:.2f} m, {math.degrees(angle):+.0f} deg')
        self.cmd_pub.publish(cmd)
        self.stopped = False

    # ---------------- nav2 mode ----------------
    def position_cb(self, msg):
        tx, ty = msg.point.x, msg.point.y
        frame = msg.header.frame_id
        if self.goal_active and self.goal_target and math.dist(self.goal_target, (tx, ty)) < self.goal_update_dist:
            return
        try:
            tf = self.tf_buffer.lookup_transform(frame, self.robot_frame, Time())
        except tf2_ros.TransformException as e:
            self.get_logger().warn(f'No robot pose in {frame}: {e}')
            return
        rx, ry = tf.transform.translation.x, tf.transform.translation.y
        dx, dy = tx - rx, ty - ry
        d = math.hypot(dx, dy)
        if d <= self.standoff:
            self.status(f'REACHED: {d:.2f} m from target')
            return
        if not self.nav_client.wait_for_server(timeout_sec=0.5):
            self.get_logger().warn('Nav2 navigate_to_pose server not available')
            return

        yaw = math.atan2(dy, dx)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = tx - self.standoff * dx / d
        goal.pose.pose.position.y = ty - self.standoff * dy / d
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.goal_target = (tx, ty)
        self.goal_active = True
        self.get_logger().info(
            f'Nav2 goal: ({goal.pose.pose.position.x:.2f}, {goal.pose.pose.position.y:.2f}) in {frame}')
        self.status('NAV2 GOAL SENT')
        self.nav_client.send_goal_async(goal).add_done_callback(self.goal_response_cb)

    def goal_response_cb(self, future):
        handle = future.result()
        if not handle.accepted:
            self.goal_active = False
            self.status('NAV2 GOAL REJECTED')
            return
        handle.get_result_async().add_done_callback(self.result_cb)

    def result_cb(self, future):
        self.goal_active = False
        self.status(f'NAV2 FINISHED (status {future.result().status})')


def main():
    rclpy.init()
    node = TargetFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

