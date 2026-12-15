"""
Drives a ground robot along a closed list of waypoints.

Used for the target vehicle and for the moving obstacle; run it in their namespace.

Subscribes  odom (nav_msgs/Odometry, world frame)
Publishes   cmd_vel (geometry_msgs/Twist)
"""

import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from drone_autonomy.geometry import wrap_angle
from drone_autonomy.node_utils import run, State


class PathDriver(Node):
    """Turn towards the next waypoint and drive. Slows down in sharp corners."""

    def __init__(self):
        super().__init__('path_driver')
        flat = self.declare_parameter('waypoints', [3.0, 0.0, 0.0, 0.0]).value
        self.waypoints = np.reshape(flat, (-1, 2))
        self.speed = self.declare_parameter('speed', 1.0).value
        self.max_turn_rate = self.declare_parameter('max_turn_rate', 0.8).value
        self.switch_distance = self.declare_parameter('switch_distance', 1.5).value
        self.index = 0
        self.command_pub = self.create_publisher(Twist, 'cmd_vel', 1)
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)

    def on_odom(self, msg):
        state = State(msg)
        offset = self.waypoints[self.index] - state.position[:2]
        if np.linalg.norm(offset) < self.switch_distance:
            self.index = (self.index + 1) % len(self.waypoints)
            offset = self.waypoints[self.index] - state.position[:2]
        error = wrap_angle(math.atan2(offset[1], offset[0]) - state.yaw)
        command = Twist()
        command.linear.x = float(self.speed * max(0.0, math.cos(error)))
        command.angular.z = float(
            np.clip(1.5 * error, -self.max_turn_rate, self.max_turn_rate))
        self.command_pub.publish(command)


def main():
    run(PathDriver)
