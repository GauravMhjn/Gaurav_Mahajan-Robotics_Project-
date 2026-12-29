#!/usr/bin/env python3
"""Camera + LiDAR target detector (sensor fusion) for the mine rover.

1. Camera: find the green target with an HSV colour mask (OpenCV).
2. Bearing: pixel column u -> angle = atan((cx - u) / fx), from camera_info.
3. Range:   take the LiDAR beam that points at that bearing (seen from the camera).
4. Position: point in base_link -> TF -> map frame (odom if no map yet).

Publishes:
  /target/detected  std_msgs/Bool
  /target/relative  geometry_msgs/PointStamped  (base_link, for visual servoing)
  /target/position  geometry_msgs/PointStamped  (map/odom, for Nav2 goals)
  /target/marker    visualization_msgs/Marker   (green cylinder in RViz)
  /target/image     sensor_msgs/Image           (camera image with box + distance)
"""
import math

import cv2
import numpy as np
import rclpy
import tf2_ros
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import Bool
from tf2_geometry_msgs import do_transform_point
from visualization_msgs.msg import Marker


class TargetDetector(Node):
    def __init__(self):
        super().__init__('target_detector')
        self.hsv_lower = np.array(self.declare_parameter('hsv_lower', [40, 80, 60]).value, np.uint8)
        self.hsv_upper = np.array(self.declare_parameter('hsv_upper', [85, 255, 255]).value, np.uint8)
        self.min_area = self.declare_parameter('min_area', 150).value
        self.target_frame = self.declare_parameter('target_frame', 'map').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        # Sensor positions in base_link (from the URDF)
        self.camera_x = self.declare_parameter('camera_x', 0.26).value
        self.lidar_x = self.declare_parameter('lidar_x', 0.05).value
        self.hfov = self.declare_parameter('horizontal_fov', 1.089).value
        self.bearing_tol = self.declare_parameter('bearing_tolerance', 0.06).value
        self.target_radius = self.declare_parameter('target_radius', 0.12).value
        self.every_n = max(1, self.declare_parameter('process_every_n', 2).value)

        self.bridge = CvBridge()
        self.fx = None
        self.cx = None
        self.scan = None
        self.frame_count = 0
        self.filtered = None
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_subscription(Image, 'camera/image_raw', self.image_cb, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, 'camera/camera_info', self.info_cb, qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.scan_cb, qos_profile_sensor_data)
        self.detected_pub = self.create_publisher(Bool, 'target/detected', 10)
        self.rel_pub = self.create_publisher(PointStamped, 'target/relative', 10)
        self.pos_pub = self.create_publisher(PointStamped, 'target/position', 10)
        self.marker_pub = self.create_publisher(Marker, 'target/marker', 10)
        self.image_pub = self.create_publisher(Image, 'target/image', 10)
        self.get_logger().info('Target detector running (green beacon, camera + LiDAR)')

    def info_cb(self, msg):
        if msg.k[0] > 0.0:
            self.fx = msg.k[0]
            self.cx = msg.k[2]

    def scan_cb(self, msg):
        self.scan = msg

    def range_at_bearing(self, bearing):
        """LiDAR point (base_link) that lies on the camera ray at this bearing."""
        scan = self.scan
        if scan is None:
            return None
        best = None
        angle = scan.angle_min
        for r in scan.ranges:
            if math.isfinite(r) and scan.range_min < r < scan.range_max:
                px = self.lidar_x + r * math.cos(angle)
                py = r * math.sin(angle)
                if px > self.camera_x:
                    seen_from_camera = math.atan2(py, px - self.camera_x)
                    if abs(seen_from_camera - bearing) < self.bearing_tol and (best is None or r < best[2]):
                        best = (px, py, r, angle)
            angle += scan.angle_increment
        if best is None:
            return None
        px, py, _, angle = best
        # LiDAR hits the front surface; move to the centre of the cylinder
        return px + self.target_radius * math.cos(angle), py + self.target_radius * math.sin(angle)

    def image_cb(self, msg):
        self.frame_count += 1
        if self.frame_count % self.every_n:
            return
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        h, w = img.shape[:2]
        fx = self.fx if self.fx else (w / 2.0) / math.tan(self.hfov / 2.0)
        cx = self.cx if self.cx is not None else w / 2.0

        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.hsv_lower, self.hsv_upper)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        detected = False
        if contours:
            c = max(contours, key=cv2.contourArea)
            if cv2.contourArea(c) >= self.min_area:
                x, y, bw, bh = cv2.boundingRect(c)
                bearing = math.atan2(cx - (x + bw / 2.0), fx)
                point = self.range_at_bearing(bearing)
                cv2.rectangle(img, (x, y), (x + bw, y + bh), (0, 0, 255), 2)
                if point is not None:
                    detected = True
                    label = f'TARGET {math.hypot(*point):.2f} m  {math.degrees(bearing):+.0f} deg'
                    self.publish_target(point, msg.header.stamp)
                else:
                    label = 'TARGET (no LiDAR range)'
                cv2.putText(img, label, (x, max(20, y - 8)), cv2.FONT_HERSHEY_SIMPLEX,
                            0.6, (0, 0, 255), 2)

        self.detected_pub.publish(Bool(data=detected))
        out = self.bridge.cv2_to_imgmsg(img, 'bgr8')
        out.header = msg.header
        self.image_pub.publish(out)

    def publish_target(self, point, stamp):
        rel = PointStamped()
        rel.header.frame_id = self.base_frame
        rel.header.stamp = stamp
        rel.point.x, rel.point.y, rel.point.z = point[0], point[1], 0.3
        self.rel_pub.publish(rel)

        for frame in (self.target_frame, 'odom'):
            try:
                tf = self.tf_buffer.lookup_transform(frame, self.base_frame, Time())
            except tf2_ros.TransformException:
                continue
            p = do_transform_point(rel, tf)
            new = (p.point.x, p.point.y)
            # Low-pass filter; reset if the estimate jumps (new target)
            if self.filtered is None or math.dist(self.filtered, new) > 1.0:
                self.filtered = new
            else:
                self.filtered = (0.7 * self.filtered[0] + 0.3 * new[0],
                                 0.7 * self.filtered[1] + 0.3 * new[1])
            p.point.x, p.point.y = self.filtered
            p.header.stamp = self.get_clock().now().to_msg()
            self.pos_pub.publish(p)
            self.publish_marker(p)
            return

    def publish_marker(self, p):
        m = Marker()
        m.header = p.header
        m.ns, m.id = 'target', 0
        m.type, m.action = Marker.CYLINDER, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = p.point.x, p.point.y, 0.3
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = 2 * self.target_radius
        m.scale.z = 0.6
        m.color.r, m.color.g, m.color.b, m.color.a = 0.0, 1.0, 0.0, 0.8
        m.lifetime = Duration(seconds=2.0).to_msg()
        self.marker_pub.publish(m)


def main():
    rclpy.init()
    node = TargetDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

