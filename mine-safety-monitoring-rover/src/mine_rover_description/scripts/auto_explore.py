#!/usr/bin/env python3
"""Autonomous exploration: obstacle detection + avoidance + own route + map saving.

  ros2 launch mine_rover_description auto_map.launch.py

1. Obstacle detection: LiDAR (/scan) + ultrasonics (/ultrasonic/*) are turned
   into points around the rover and split into 6 sectors
   (front, front-left, front-right, left, right, rear) = free distance per side.
2. Avoidance / own route (no map, no Nav2, no keyboard):
     CRUISE  drive forward in the middle of the free space, steer away from
             obstacles on either side, slow down when something is ahead
     TURN    blocked ahead -> turn on the spot to the side with more room
             until the way is clear (dead end -> U-turn, so it drives back)
     BACKUP  too close to turn -> reverse a little first
   Commands go to /cmd_vel -> safety_filter.py -> rover.
3. The route actually driven is published as /explore/path (nav_msgs/Path).
4. Map: /map from slam_toolbox is saved as mine_map.pgm + mine_map.yaml every
   save_interval s, when exploration is finished (drove >= min_distance m and
   the map stopped growing for idle_time s) and on Ctrl+C.
"""
import math
import os
import shutil
import time

import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

try:
    from rclpy.executors import ExternalShutdownException
except ImportError:
    ExternalShutdownException = KeyboardInterrupt

FRONT, FRONT_LEFT, FRONT_RIGHT, LEFT, RIGHT, REAR = range(6)


def clamp(value, limit):
    return max(-limit, min(limit, value))


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def write_map(msg, path):
    """OccupancyGrid -> path.pgm + path.yaml (same format as nav2 map_saver)."""
    w, h, res = msg.info.width, msg.info.height, msg.info.resolution
    data = np.array(msg.data, dtype=np.int16).reshape(h, w)
    img = np.full((h, w), 205, np.uint8)          # unknown
    img[(data >= 0) & (data <= 25)] = 254          # free
    img[data >= 65] = 0                            # occupied
    img = np.flipud(img)                           # image row 0 = top of the map
    o = msg.info.origin
    name = os.path.basename(path)
    with open(path + '.pgm.tmp', 'wb') as f:
        f.write(f'P5\n# CREATOR: auto_explore.py {res:.3f} m/pix\n{w} {h}\n255\n'.encode())
        f.write(img.tobytes())
    with open(path + '.yaml.tmp', 'w') as f:
        f.write(f'image: {name}.pgm\nmode: trinary\nresolution: {res:.3f}\n'
                f'origin: [{o.position.x:.3f}, {o.position.y:.3f}, {yaw_of(o.orientation):.3f}]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
    os.replace(path + '.pgm.tmp', path + '.pgm')
    os.replace(path + '.yaml.tmp', path + '.yaml')


class AutoExplore(Node):
    def __init__(self):
        super().__init__('auto_explore')
        p = self.declare_parameter
        self.base_frame = p('base_frame', 'base_footprint').value
        # Driving (distances from the robot centre; nose is 0.28 m ahead of it)
        self.cruise_speed = p('cruise_speed', 0.25).value
        self.min_speed = p('min_speed', 0.06).value
        self.turn_speed = p('turn_speed', 0.5).value
        self.max_angular = p('max_angular', 0.6).value
        self.stop_distance = p('stop_distance', 0.60).value
        self.avoid_distance = p('avoid_distance', 1.30).value
        self.clear_distance = p('clear_distance', 1.60).value
        self.side_min = p('side_min', 0.40).value
        self.backup_distance = p('backup_distance', 0.45).value
        self.rear_min = p('rear_min', 0.55).value
        self.k_avoid = p('k_avoid', 0.9).value
        self.k_center = p('k_center', 0.6).value
        self.center_range = p('center_range', 2.0).value
        self.backup_speed = p('backup_speed', 0.10).value
        self.backup_time = p('backup_time', 1.5).value
        self.turn_timeout = p('turn_timeout', 14.0).value
        self.keep_turn_dir = p('keep_turn_direction_s', 4.0).value
        self.blocked_timeout = p('blocked_timeout', 1.0).value
        # Obstacle detection
        self.front_half_angle = p('front_half_angle', 0.45).value
        self.corridor_half_width = p('corridor_half_width', 0.30).value
        self.us_max_range = p('ultrasonic_max_range', 2.0).value
        self.sector_max = p('sector_max', 10.0).value
        self.data_timeout = p('data_timeout', 1.0).value
        self.memory_time = p('low_obstacle_memory', 6.0).value
        # Map saving (wall-clock seconds)
        self.map_path = os.path.expanduser(
            p('map_path', '~/mine_ws/src/mine_rover_description/maps/mine_map').value)
        self.save_interval = p('save_interval', 60.0).value
        self.min_distance = p('min_distance', 30.0).value
        self.idle_time = p('idle_time', 60.0).value
        self.growth = p('map_growth_threshold', 0.01).value
        self.max_time = p('max_time', 1500.0).value

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.sensor_tf = {}          # frame -> (x, y, yaw) in base_frame
        self.sources = {}            # name -> (points Nx2, receive time)
        self.memory = []             # ultrasonic points in odom: (points Nx2, time)
        self.state = 'CRUISE'
        self.state_time = self.get_clock().now()
        self.turn_dir = 1.0
        self.last_turn_end = None
        self.blocked_since = None
        self.stopped = False
        self.done = False
        self.obstacle_armed = True
        # route + map
        self.path = Path()
        self.last_pose = None
        self.distance = 0.0
        self.map_msg = None
        self.map_area = 0.0
        self.area_ref = 0.0
        self.saved_area = 0.0
        self.start = time.monotonic()
        self.last_growth = self.start
        self.last_save = None
        self.backed_up = False
        self.last_report = 0.0

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.status_pub = self.create_publisher(String, 'explore/status', 10)
        self.path_pub = self.create_publisher(Path, 'explore/path', 10)
        self.create_subscription(LaserScan, 'scan', lambda m: self.scan_cb(m, 'lidar', None),
                                 qos_profile_sensor_data)
        for name in ('front', 'left', 'right'):
            self.create_subscription(LaserScan, f'ultrasonic/{name}',
                                     lambda m, n=name: self.scan_cb(m, f'us_{n}', self.us_max_range),
                                     qos_profile_sensor_data)
        self.create_subscription(String, 'safety/status', self.safety_cb, 10)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, 'map', self.map_cb, map_qos)
        self.create_timer(0.1, self.loop)
        self.create_timer(1.0, self.route_and_map)
        self.get_logger().info(
            f'AUTO EXPLORE started: obstacle avoidance + SLAM map -> {self.map_path}.yaml '
            f'(saved every {self.save_interval:.0f} s, at the end and on Ctrl+C)')

    # ================= obstacle detection =================
    def scan_cb(self, scan, name, max_range):
        pose = self.sensor_tf.get(scan.header.frame_id)
        if pose is None:
            try:
                t = self.tf_buffer.lookup_transform(self.base_frame, scan.header.frame_id, Time())
            except tf2_ros.TransformException:
                return
            pose = (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))
            self.sensor_tf[scan.header.frame_id] = pose
        ranges = np.asarray(scan.ranges, dtype=np.float64)
        angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment + pose[2]
        top = scan.range_max if max_range is None else min(scan.range_max, max_range)
        valid = np.isfinite(ranges) & (ranges > scan.range_min) & (ranges < top)
        r, a = ranges[valid], angles[valid]
        pts = np.column_stack((pose[0] + r * np.cos(a), pose[1] + r * np.sin(a)))
        now = self.get_clock().now()
        self.sources[name] = (pts, now)
        # Ultrasonic echoes are remembered in odom: a low rock under the LiDAR plane
        # is no longer in any beam once the rover is beside it, but must still be avoided.
        if name.startswith('us_') and len(pts):
            odom = self.base_pose('odom')
            if odom is not None:
                tx, ty, c, s = odom
                world = np.column_stack((tx + c * pts[:, 0] - s * pts[:, 1], ty + s * pts[:, 0] + c * pts[:, 1]))
                self.memory.append((world, now))

    def base_pose(self, frame):
        """Robot pose in frame as (x, y, cos yaw, sin yaw), or None if no TF."""
        try:
            t = self.tf_buffer.lookup_transform(frame, self.base_frame, Time())
        except tf2_ros.TransformException:
            return None
        yaw = yaw_of(t.transform.rotation)
        return t.transform.translation.x, t.transform.translation.y, math.cos(yaw), math.sin(yaw)

    def memory_points(self, now):
        self.memory = [(w, t) for w, t in self.memory
                       if (now - t).nanoseconds * 1e-9 < self.memory_time]
        odom = self.base_pose('odom')
        if odom is None or not self.memory:
            return None
        tx, ty, c, s = odom
        w = np.vstack([w for w, _ in self.memory])
        dx, dy = w[:, 0] - tx, w[:, 1] - ty
        return np.column_stack((c * dx + s * dy, -s * dx + c * dy))

    def sectors(self):
        """Closest obstacle (m, from robot centre) in each of the 6 sectors."""
        best = [self.sector_max] * 6
        now = self.get_clock().now()
        a_f = self.front_half_angle
        groups = [pts for pts, stamp in self.sources.values()
                  if (now - stamp).nanoseconds * 1e-9 <= self.data_timeout]
        memory = self.memory_points(now)
        if memory is not None:
            groups.append(memory)
        for pts in groups:
            if len(pts) == 0:
                continue
            x, y = pts[:, 0], pts[:, 1]
            d = np.hypot(x, y)
            a = np.arctan2(y, x)
            masks = [
                (x > 0) & ((np.abs(y) <= self.corridor_half_width) | (np.abs(a) <= a_f)),  # front
                (a > a_f) & (a <= 1.1),          # front_left
                (a < -a_f) & (a >= -1.1),        # front_right
                (a > 1.1) & (a <= 2.0),          # left
                (a < -1.1) & (a >= -2.0),        # right
                (x < 0) & ((np.abs(y) <= self.corridor_half_width) | (np.abs(a) >= 2.3)),  # rear
            ]
            for i, m in enumerate(masks):
                if np.any(m):
                    best[i] = min(best[i], float(np.min(d[m])))
        return best

    def safety_cb(self, msg):
        # safety_filter refuses forward motion (e.g. too close) -> turn away after a moment
        if msg.data.startswith('STOP') and 'ahead' in msg.data:
            if self.blocked_since is None:
                self.blocked_since = self.get_clock().now()
        else:
            self.blocked_since = None

    # ================= avoidance + own route =================
    def seconds_since(self, t):
        return (self.get_clock().now() - t).nanoseconds * 1e-9

    def set_state(self, state, why=''):
        if state != self.state:
            if self.state == 'TURN':
                self.last_turn_end = self.get_clock().now()
            if state in ('TURN', 'BACKUP'):
                side = 'LEFT' if self.turn_dir > 0 else 'RIGHT'
                self.get_logger().info(f'OBSTACLE {why} -> {state}{" " + side if state == "TURN" else ""}')
        self.state = state
        self.state_time = self.get_clock().now()

    def choose_turn_dir(self, s):
        if self.last_turn_end is not None and self.seconds_since(self.last_turn_end) < self.keep_turn_dir:
            return self.turn_dir   # keep the same direction: no left-right dithering
        room_left = s[FRONT_LEFT] + min(s[FRONT_LEFT], s[LEFT])
        room_right = s[FRONT_RIGHT] + min(s[FRONT_RIGHT], s[RIGHT])
        return 1.0 if room_left >= room_right else -1.0

    def repulsion(self, d):
        return max(0.0, (self.avoid_distance - d) / self.avoid_distance)

    def stop(self, status):
        if not self.stopped:
            self.cmd_pub.publish(Twist())
            self.stopped = True
        self.status_pub.publish(String(data=status))

    def loop(self):
        if self.done:
            self.stop('DONE: exploration finished, map saved')
            return
        if 'lidar' not in self.sources or \
                self.seconds_since(self.sources['lidar'][1]) > self.data_timeout:
            self.stop('WAITING FOR /scan')
            return
        s = self.sectors()
        cmd = Twist()
        blocked = self.blocked_since is not None and \
            self.seconds_since(self.blocked_since) > self.blocked_timeout

        if self.state == 'CRUISE':
            if s[FRONT] < self.stop_distance or blocked:
                self.turn_dir = self.choose_turn_dir(s)
                why = f'{s[FRONT]:.2f} m ahead'
                back = s[FRONT] < self.backup_distance and s[REAR] > self.rear_min
                self.set_state('BACKUP' if back else 'TURN', why)
                self.blocked_since = None
            else:
                speed = self.cruise_speed
                if s[FRONT] < self.avoid_distance:
                    ratio = (s[FRONT] - self.stop_distance) / (self.avoid_distance - self.stop_distance)
                    speed = self.min_speed + (self.cruise_speed - self.min_speed) * ratio
                # obstacle closer on the right -> turn left, and the other way round
                w = self.k_avoid * (self.repulsion(s[FRONT_RIGHT]) - self.repulsion(s[FRONT_LEFT]))
                # something straight ahead: lean towards the side with more room
                if s[FRONT] < self.avoid_distance:
                    side = 1.0 if s[FRONT_LEFT] + s[LEFT] >= s[FRONT_RIGHT] + s[RIGHT] else -1.0
                    w += side * self.k_avoid * self.repulsion(s[FRONT])
                    if self.obstacle_armed:
                        self.obstacle_armed = False
                        self.get_logger().info(f"OBSTACLE {s[FRONT]:.2f} m ahead -> steering "
                                               f"{'LEFT' if side > 0 else 'RIGHT'} around it")
                elif s[FRONT] > self.avoid_distance + 0.4:
                    self.obstacle_armed = True
                # keep to the middle of the free space
                if s[LEFT] < self.center_range and s[RIGHT] < self.center_range:
                    w += self.k_center * (s[LEFT] - s[RIGHT]) / 2.0
                cmd.angular.z = clamp(w, self.max_angular)
                cmd.linear.x = speed * max(0.3, 1.0 - 0.5 * abs(cmd.angular.z) / self.max_angular)

        if self.state == 'BACKUP':
            if s[REAR] < self.rear_min or self.seconds_since(self.state_time) > self.backup_time:
                self.set_state('TURN', 'still blocked')
            else:
                cmd.linear.x = -self.backup_speed

        if self.state == 'TURN':
            clear = (s[FRONT] > self.clear_distance and s[FRONT_LEFT] > self.side_min
                     and s[FRONT_RIGHT] > self.side_min)
            if clear and self.seconds_since(self.state_time) > 0.5:
                self.set_state('CRUISE')
                self.get_logger().info(f'Way clear ({s[FRONT]:.1f} m) -> CRUISE')
            elif self.seconds_since(self.state_time) > self.turn_timeout:
                self.turn_dir = -self.turn_dir
                self.set_state('BACKUP', 'no free direction')
            else:
                cmd.angular.z = self.turn_dir * self.turn_speed

        self.status_pub.publish(String(
            data=f'{self.state}: front {s[FRONT]:.2f} m, left {s[LEFT]:.2f} m, right {s[RIGHT]:.2f} m'))
        self.cmd_pub.publish(cmd)
        self.stopped = False

    # ================= route + map (1 Hz) =================
    def map_cb(self, msg):
        self.map_msg = msg
        self.map_area = np.count_nonzero(np.asarray(msg.data, dtype=np.int16) >= 0) * msg.info.resolution ** 2
        if self.map_area > self.area_ref * (1.0 + self.growth):
            self.area_ref = self.map_area
            self.last_growth = time.monotonic()

    def route_and_map(self):
        try:
            t = self.tf_buffer.lookup_transform('map', self.base_frame, Time())
        except tf2_ros.TransformException:
            t = None
        if t is not None:
            x, y = t.transform.translation.x, t.transform.translation.y
            if self.last_pose is None or math.hypot(x - self.last_pose[0], y - self.last_pose[1]) > 0.1:
                if self.last_pose is not None and math.hypot(x - self.last_pose[0], y - self.last_pose[1]) < 1.0:
                    self.distance += math.hypot(x - self.last_pose[0], y - self.last_pose[1])
                self.last_pose = (x, y)
                ps = PoseStamped()
                ps.header.frame_id = 'map'
                ps.pose.position.x, ps.pose.position.y = x, y
                ps.pose.orientation = t.transform.rotation
                self.path.poses.append(ps)
            self.path.header.frame_id = 'map'
            self.path.header.stamp = self.get_clock().now().to_msg()
            self.path_pub.publish(self.path)

        if self.done:
            return
        now = time.monotonic()
        if now - self.last_report > 10.0:
            self.last_report = now
            pos = '(?, ?)' if self.last_pose is None else f'({self.last_pose[0]:.1f}, {self.last_pose[1]:.1f})'
            self.get_logger().info(f'[{now - self.start:5.0f} s] {self.state} at {pos} | '
                                   f'driven {self.distance:.1f} m | map {self.map_area:.0f} m2')
        if self.map_msg is not None and self.map_area > self.saved_area and \
                (self.last_save is None or now - self.last_save > self.save_interval):
            self.save_map('autosave')
        idle = now - self.last_growth
        if (self.distance >= self.min_distance and idle > self.idle_time) or now - self.start > self.max_time:
            self.done = True
            self.cmd_pub.publish(Twist())
            self.get_logger().info(f'EXPLORATION FINISHED: driven {self.distance:.1f} m, '
                                   f'map stopped growing for {idle:.0f} s -> rover stopped')
            self.save_map('final')

    def save_map(self, reason):
        if self.map_msg is None:
            self.get_logger().warn('No /map from slam_toolbox yet - nothing to save')
            return
        if not self.backed_up:
            self.backed_up = True
            if os.path.exists(self.map_path + '.yaml'):
                bak = os.path.join(os.path.dirname(self.map_path), 'backup_' + time.strftime('%Y%m%d_%H%M%S'))
                os.makedirs(bak, exist_ok=True)
                for ext in ('.yaml', '.pgm'):
                    if os.path.exists(self.map_path + ext):
                        shutil.copy2(self.map_path + ext, bak)
                self.get_logger().info(f'Old map backed up to {bak}')
        try:
            os.makedirs(os.path.dirname(self.map_path), exist_ok=True)
            write_map(self.map_msg, self.map_path)
        except OSError as e:
            self.get_logger().error(f'Could not save map: {e}')
            return
        self.last_save = time.monotonic()
        self.saved_area = self.map_area
        self.get_logger().info(f'MAP SAVED ({reason}): {self.map_area:.0f} m2 -> {self.map_path}.yaml')


def main():
    rclpy.init()
    node = AutoExplore()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    if node.map_msg is not None and not node.done:
        node.save_map('on Ctrl+C')
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
