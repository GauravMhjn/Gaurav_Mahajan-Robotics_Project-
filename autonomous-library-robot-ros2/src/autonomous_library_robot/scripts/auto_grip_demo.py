#!/usr/bin/env python3
"""
Autonomous book pick for the library robot (Gazebo Classic + ROS 2 Humble).

Sequence: raise lift to the book's height -> drive in front of the shelf and turn to
face it -> extend slide -> close fingers -> attach book -> pull it out -> drive home.

Run after `ros2 launch autonomous_library_robot gazebo.launch.py`:
    ros2 run autonomous_library_robot auto_grip_demo.py
    ros2 run autonomous_library_robot auto_grip_demo.py --ros-args -p book:=dynamic_book_blue
"""
import math
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray
from gazebo_msgs.srv import GetEntityState, SetEntityState

ROBOT = 'library_robot'
GRIPPER_LINK = 'library_robot::horizontal_slider_link'

# Robot geometry taken from library_robot.urdf.xacro (robot standing on the floor):
#   gripper height  = 0.075 (base) + 0.25 (column) + 0.15 (carriage) + lift = 0.475 + lift
#   finger span (x) = 0.20 + slide ... 0.38 + slide, in front of base_footprint
GRIPPER_Z_AT_ZERO_LIFT = 0.475
SLIDE_OUT = 0.22            # full reach, fingers then cover 0.42..0.60 m in front of base
STANDOFF = 0.52             # base_footprint -> book centre distance when gripping
FINGER_CLOSE = 0.012        # finger inner faces end ~0.5 mm from a 45 mm thick book
LIFT_CLEARANCE = 0.015      # raise the book off the shelf board before pulling it out
CARRY_LIFT = 0.10           # lift height while driving back with the book

# Base alignment: finger-to-book side gap is ~12 mm, so stay well inside that
POS_TOL = 0.004             # m
YAW_TOL = 0.004             # rad
MIN_SPEED = 0.01            # m/s
MIN_TURN = 0.02             # rad/s


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v, limit):
    return max(-limit, min(limit, v))


class BookPicker(Node):
    def __init__(self):
        super().__init__('auto_grip_demo')
        self.book = self.declare_parameter('book', 'dynamic_book_red').value

        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.joint_pub = self.create_publisher(
            Float64MultiArray, '/carriage_position_controller/commands', 10)
        self.get_state = self.create_client(GetEntityState, '/gazebo/get_entity_state')
        self.set_state = self.create_client(SetEntityState, '/gazebo/set_entity_state')

        # [vertical_lift, horizontal_slide, left_finger, right_finger]
        self.joints = [0.0, 0.0, 0.0, 0.0]

        self.attach_req = None
        self.attach_future = None
        self.create_timer(1.0 / 30.0, self.hold_book)

    # ---------------------------------------------------------------- helpers
    def wait_for_sim(self):
        for client in (self.get_state, self.set_state):
            while not client.wait_for_service(timeout_sec=2.0):
                self.get_logger().warn(
                    f'Waiting for {client.srv_name} (is gazebo_ros_state in the world?)')
        while self.joint_pub.get_subscription_count() == 0:
            self.get_logger().warn('Waiting for carriage_position_controller to be active...')
            time.sleep(2.0)

    def entity_pose(self, name, reference=''):
        req = GetEntityState.Request()
        req.name = name
        req.reference_frame = reference
        res = self.get_state.call(req)
        if not res.success:
            raise RuntimeError(f'Gazebo has no entity named "{name}"')
        return res.state.pose

    def robot_pose(self):
        p = self.entity_pose(ROBOT)
        return p.position.x, p.position.y, yaw_from_quat(p.orientation)

    def move_joints(self, lift=None, slide=None, fingers=None, duration=1.5):
        """Ramp the carriage joints smoothly to the requested positions."""
        start = list(self.joints)
        goal = list(self.joints)
        if lift is not None:
            goal[0] = min(max(lift, 0.0), 0.80)
        if slide is not None:
            goal[1] = min(max(slide, 0.0), 0.22)
        if fingers is not None:
            goal[2], goal[3] = -fingers, fingers
        steps = max(1, int(duration * 25))
        for i in range(1, steps + 1):
            s = i / steps
            self.joints = [a + (b - a) * s for a, b in zip(start, goal)]
            self.joint_pub.publish(Float64MultiArray(data=self.joints))
            time.sleep(duration / steps)
        time.sleep(0.5)

    def drive_to(self, x, y, yaw, turn_first=False, timeout=60.0):
        """Holonomic P-controller on the true Gazebo pose (planar_move plugin)."""
        if turn_first:
            rx, ry, _ = self.robot_pose()
            self.drive_to(rx, ry, yaw, timeout=timeout)
        end = time.time() + timeout
        while time.time() < end:
            rx, ry, ryaw = self.robot_pose()
            ex, ey, eyaw = x - rx, y - ry, wrap(yaw - ryaw)
            dist = math.hypot(ex, ey)
            if dist < POS_TOL and abs(eyaw) < YAW_TOL:
                break
            cmd = Twist()
            vx = math.cos(ryaw) * ex + math.sin(ryaw) * ey
            vy = -math.sin(ryaw) * ex + math.cos(ryaw) * ey
            cmd.linear.x = clamp(1.2 * vx, 0.20)
            cmd.linear.y = clamp(1.2 * vy, 0.20)
            cmd.angular.z = clamp(1.5 * eyaw, 0.60)
            # Minimum speed so the robot cannot stall just short of the target
            speed = math.hypot(cmd.linear.x, cmd.linear.y)
            if dist >= POS_TOL and speed < MIN_SPEED:
                cmd.linear.x *= MIN_SPEED / speed
                cmd.linear.y *= MIN_SPEED / speed
            if abs(eyaw) >= YAW_TOL and abs(cmd.angular.z) < MIN_TURN:
                cmd.angular.z = math.copysign(MIN_TURN, eyaw)
            self.cmd_vel_pub.publish(cmd)
            time.sleep(0.05)
        else:
            self.get_logger().warn(
                f'drive_to timed out: target ({x:.3f}, {y:.3f}, {yaw:.3f}) '
                f'robot ({rx:.3f}, {ry:.3f}, {ryaw:.3f}) - continuing from current pose')
        self.cmd_vel_pub.publish(Twist())
        time.sleep(0.3)

    def attach(self):
        """Freeze the book's pose relative to the gripper (works like a grasp plugin)."""
        offset = self.entity_pose(self.book, GRIPPER_LINK)
        req = SetEntityState.Request()
        req.state.name = self.book
        req.state.reference_frame = GRIPPER_LINK
        req.state.pose = offset
        self.attach_req = req

    def hold_book(self):
        if self.attach_req is None:
            return
        if self.attach_future is not None and not self.attach_future.done():
            return
        self.attach_future = self.set_state.call_async(self.attach_req)

    # --------------------------------------------------------------- sequence
    def run(self):
        print('=' * 50)
        print('  LIBRARY ROBOT: AUTONOMOUS BOOK GRIP SEQUENCE  ')
        print('=' * 50)
        self.wait_for_sim()

        home_x, home_y, home_yaw = self.robot_pose()
        book = self.entity_pose(self.book).position
        side = 1.0 if book.y > 0.0 else -1.0          # which shelf the book is on
        face_yaw = side * math.pi / 2.0                 # turn to face that shelf
        grip_lift = book.z - GRIPPER_Z_AT_ZERO_LIFT
        print(f'\nTarget {self.book} at x={book.x:.3f} y={book.y:.3f} z={book.z:.3f}')

        # STEP 1: lift while far from the shelf so the fingers cannot hit a shelf board
        print(f'\n[Step 1] Opening gripper and raising lift to book height ({grip_lift:.3f} m)...')
        self.move_joints(lift=grip_lift, slide=0.0, fingers=0.0, duration=2.0)

        # STEP 2: drive in front of the book and face the shelf
        print('\n[Step 2] Driving to the shelf and turning to face the book...')
        self.drive_to(home_x, home_y, face_yaw, turn_first=True)
        self.drive_to(book.x, book.y - side * STANDOFF, face_yaw)
        print('>>> Robot aligned with the book.')

        # STEP 3: reach in
        print('\n[Step 3] Extending horizontal slide into the bookshelf...')
        self.move_joints(slide=SLIDE_OUT, duration=2.0)

        # STEP 4: grip
        print('\n[Step 4] Clamping gripper fingers onto the book...')
        self.move_joints(fingers=FINGER_CLOSE, duration=1.0)
        self.attach()
        time.sleep(0.5)
        print('>>> Book gripped!')

        # STEP 5: pull it out
        print('\n[Step 5] Lifting book off the shelf and retracting slide...')
        self.move_joints(lift=grip_lift + LIFT_CLEARANCE, duration=0.8)
        self.move_joints(slide=0.0, duration=2.0)

        # STEP 6: return home carrying the book
        print('\n[Step 6] Returning to start position with the book...')
        self.drive_to(book.x, book.y - side * (STANDOFF + 0.25), face_yaw)
        self.move_joints(lift=CARRY_LIFT, duration=2.0)
        self.drive_to(home_x, home_y, face_yaw)
        self.drive_to(home_x, home_y, home_yaw)

        print('\n' + '=' * 50)
        print('  BOOK RETRIEVAL COMPLETE! (Ctrl+C to release and exit)')
        print('=' * 50)


def main():
    rclpy.init()
    node = BookPicker()
    spinner = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spinner.start()
    try:
        node.run()
        while rclpy.ok():
            time.sleep(0.5)   # keep holding the book
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_vel_pub.publish(Twist())
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
