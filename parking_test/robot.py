"""Stands in for the TurtleBot 4 hardware. Nav2 itself is not simulated.

Listens to the speed commands Nav2 sends, moves a pretend robot around the arena map,
and publishes what the real one would: wheel odometry and laser scans.
"""
import math
import sys
import time
from collections import deque

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

# iRobot Create 3 base, from iRobot's own simulator (create3_sim).
WHEEL_TO_CENTER = 0.233 / 2  # m
WHEEL_ACCELERATION = 0.9     # m/s2
WHEEL_TOP_SPEED = 0.306      # m/s, with the safety limits on

# These four are estimates, not measurements.
COMMAND_DELAY = 0.05         # s
WHEEL_SIZE_ERROR = 0.01      # each wheel is about 1% off, for a whole run
WHEEL_NOISE = 0.02           # 2% on every reading
LASER_NOISE = 0.01           # m

BEAMS = np.linspace(-math.pi, math.pi, 360, endpoint=False)
STEPS = np.arange(0.15, 6.0, 0.02)  # distances to look for a wall along each beam


def drive(pose, left, right, dt):
    """Move a two-wheeled robot for dt seconds. Returns the new pose and its speeds."""
    x, y, yaw = pose
    forward, turn = (left + right) / 2, (right - left) / (2 * WHEEL_TO_CENTER)
    middle = yaw + turn * dt / 2
    pose = (x + forward * dt * math.cos(middle), y + forward * dt * math.sin(middle), yaw + turn * dt)
    return pose, forward, turn


class Robot(Node):
    def __init__(self, map_file, track_file, seed):
        super().__init__('robot')
        self.random = np.random.default_rng(seed)
        self.load_map(map_file)

        self.pose = (0.0, 0.0, 0.0)            # where the robot really is
        self.odometry = (0.0, 0.0, 0.0)        # where its wheels say it is
        self.map_to_odom = (0.0, 0.0, 0.0)     # AMCL's correction between the two
        self.wheels = [0.0, 0.0]
        self.wheel_scale = 1 + self.random.normal(0, WHEEL_SIZE_ERROR, 2)
        self.command, self.waiting = (0.0, 0.0), deque()

        self.create_subscription(Twist, '/cmd_vel', self.on_command, 10)
        self.create_subscription(TFMessage, '/tf', self.on_transform, 50)
        self.odom_out = self.create_publisher(Odometry, '/odom', 10)
        self.scan_out = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.transforms = TransformBroadcaster(self)
        self.fixed_transforms = StaticTransformBroadcaster(self)
        self.fixed_transforms.sendTransform([
            self.transform('base_footprint', 'base_link', (0.0, 0.0, 0.0)),
            self.transform('base_link', 'laser', (0.0, 0.0, 0.0)),
        ])

        self.track = open(track_file, 'w', buffering=1)
        self.track.write('t,x,y,yaw,believed_x,believed_y,forward\n')
        self.last = time.time()
        self.create_timer(0.02, self.move)
        self.create_timer(0.125, self.scan)

    def load_map(self, map_file):
        info = yaml.safe_load(open(map_file))
        header, size, _, pixels = open(map_file.replace('.yaml', '.pgm'), 'rb').read().split(b'\n', 3)
        width, height = map(int, size.split())
        self.walls = np.frombuffer(pixels, np.uint8).reshape(height, width)[::-1] == 0
        self.cell, self.origin = info['resolution'], info['origin']

    def transform(self, parent, child, pose):
        message = TransformStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id, message.child_frame_id = parent, child
        message.transform.translation.x, message.transform.translation.y = pose[0], pose[1]
        message.transform.rotation.z = math.sin(pose[2] / 2)
        message.transform.rotation.w = math.cos(pose[2] / 2)
        return message

    def on_command(self, message):
        self.waiting.append((time.time() + COMMAND_DELAY, message.linear.x, message.angular.z))

    def on_transform(self, message):
        for item in message.transforms:
            if item.child_frame_id == 'odom':
                move, turn = item.transform.translation, item.transform.rotation
                self.map_to_odom = (move.x, move.y, 2 * math.atan2(turn.z, turn.w))

    def move(self):
        now = time.time()
        dt, self.last = min(now - self.last, 0.1), now
        while self.waiting and self.waiting[0][0] <= now:
            _, *self.command = self.waiting.popleft()

        forward, turn = self.command
        for side, sign in ((0, -1), (1, 1)):
            wanted = np.clip(forward + sign * turn * WHEEL_TO_CENTER, -WHEEL_TOP_SPEED, WHEEL_TOP_SPEED)
            limit = WHEEL_ACCELERATION * dt
            self.wheels[side] += float(np.clip(wanted - self.wheels[side], -limit, limit))

        self.pose, real_forward, _ = drive(self.pose, *self.wheels, dt)
        felt = np.array(self.wheels) * self.wheel_scale * (1 + self.random.normal(0, WHEEL_NOISE, 2))
        self.odometry, forward, turn = drive(self.odometry, float(felt[0]), float(felt[1]), dt)

        transform = self.transform('odom', 'base_footprint', self.odometry)
        self.transforms.sendTransform(transform)
        message = Odometry(header=transform.header, child_frame_id='base_footprint')
        message.pose.pose.position.x, message.pose.pose.position.y = self.odometry[0], self.odometry[1]
        message.pose.pose.orientation = transform.transform.rotation
        message.twist.twist.linear.x, message.twist.twist.angular.z = forward, turn
        self.odom_out.publish(message)

        # Where Nav2 believes the robot is: the odometry, corrected by AMCL.
        x, y, yaw = self.map_to_odom
        believed_x = x + self.odometry[0] * math.cos(yaw) - self.odometry[1] * math.sin(yaw)
        believed_y = y + self.odometry[0] * math.sin(yaw) + self.odometry[1] * math.cos(yaw)
        self.track.write(f'{now:.3f},{self.pose[0]:.4f},{self.pose[1]:.4f},{self.pose[2]:.4f},'
                         f'{believed_x:.4f},{believed_y:.4f},{real_forward:.4f}\n')

    def scan(self):
        x, y, yaw = self.pose
        angles = BEAMS + yaw
        column = ((x + np.outer(np.cos(angles), STEPS) - self.origin[0]) / self.cell).astype(int)
        row = ((y + np.outer(np.sin(angles), STEPS) - self.origin[1]) / self.cell).astype(int)
        inside = (column >= 0) & (column < self.walls.shape[1]) & (row >= 0) & (row < self.walls.shape[0])
        hit = np.zeros(column.shape, bool)
        hit[inside] = self.walls[row[inside], column[inside]]
        distance = STEPS[hit.argmax(1)] + self.random.normal(0, LASER_NOISE, len(BEAMS))

        message = LaserScan(angle_min=float(BEAMS[0]), angle_max=float(BEAMS[-1]),
                            angle_increment=2 * math.pi / len(BEAMS),
                            scan_time=0.125, range_min=0.15, range_max=12.0)
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'laser'
        message.ranges = np.where(hit.any(1), distance, np.inf).astype(np.float32).tolist()
        self.scan_out.publish(message)


rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # run.sh stops this program with a plain kill
rclpy.spin(Robot(sys.argv[1], sys.argv[2], int(sys.argv[3])))
