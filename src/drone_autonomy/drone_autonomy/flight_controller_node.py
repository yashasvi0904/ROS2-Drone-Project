"""
Flight controller: keeps the drone in the air and makes it follow velocity commands.

Subscribes  /odom (nav_msgs/Odometry), /cmd_vel (geometry_msgs/Twist)
Publishes   /wrench (geometry_msgs/Wrench), /flight_state (std_msgs/String), TF world->base_link
Services    /takeoff, /land (std_srvs/Trigger)

/cmd_vel is in the heading frame: linear.x forward, linear.y left, linear.z up, angular.z turn
left. Without commands, or when they stop arriving, the drone holds its position.
"""

import math

from geometry_msgs.msg import TransformStamped, Twist, Wrench
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from drone_autonomy.attitude_control import VelocityAttitudeController
from drone_autonomy.geometry import clamp_norm, wrap_angle, yaw_rotation
from drone_autonomy.node_utils import LATCHED, run, State

IDLE, TAKEOFF, FLYING, LANDING = 'IDLE', 'TAKEOFF', 'FLYING', 'LANDING'


class FlightController(Node):
    """Runs once per odometry message (100 Hz)."""

    def __init__(self):
        super().__init__('flight_controller')
        self.takeoff_height = self.declare_parameter('takeoff_height', 2.0).value
        self.auto_takeoff = self.declare_parameter('auto_takeoff', True).value
        self.max_speed = self.declare_parameter('max_speed', 5.0).value
        self.max_climb = self.declare_parameter('max_climb', 1.5).value
        self.max_yaw_rate = self.declare_parameter('max_yaw_rate', 1.5).value
        self.command_timeout = self.declare_parameter('command_timeout', 0.5).value

        self.controller = VelocityAttitudeController()
        self.mode = None
        self.state = None
        self.command = np.zeros(4)      # vx, vy, vz, yaw rate in the heading frame
        self.command_time = -math.inf
        self.hold_xy = None             # position to keep while there is no command
        self.height_sp = 0.0
        self.yaw_sp = 0.0
        self.landed_since = None
        self.last_tf = 0.0

        self.wrench_pub = self.create_publisher(Wrench, 'wrench', 1)
        self.mode_pub = self.create_publisher(String, 'flight_state', LATCHED)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Twist, 'cmd_vel', self.on_command, 1)
        self.create_service(Trigger, 'takeoff', self.on_takeoff)
        self.create_service(Trigger, 'land', self.on_land)
        self.set_mode(IDLE)

    def set_mode(self, mode):
        if mode != self.mode:
            self.mode = mode
            self.mode_pub.publish(String(data=mode))
            self.get_logger().info('Flight state: %s' % mode)

    # ---------------------------------------------------------------- inputs

    def on_command(self, msg):
        command = np.array([msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.z])
        if not np.all(np.isfinite(command)) or self.state is None:
            return
        command[:2] = clamp_norm(command[:2], self.max_speed)
        command[2] = np.clip(command[2], -self.max_climb, self.max_climb)
        command[3] = np.clip(command[3], -self.max_yaw_rate, self.max_yaw_rate)
        self.command = command
        self.command_time = self.state.time

    def on_takeoff(self, request, response):
        response.success = self.start_takeoff()
        response.message = self.mode
        return response

    def on_land(self, request, response):
        response.success = self.mode in (TAKEOFF, FLYING)
        if response.success:
            self.hold_xy = self.state.position[:2].copy()
            self.landed_since = None
            self.set_mode(LANDING)
        response.message = self.mode
        return response

    def start_takeoff(self):
        if self.state is None or self.mode != IDLE:
            return False
        self.controller.reset()
        self.hold_xy = self.state.position[:2].copy()
        self.height_sp = self.state.position[2]
        self.yaw_sp = self.state.yaw
        self.set_mode(TAKEOFF)
        return True

    # ---------------------------------------------------------------- control loop

    def on_odom(self, msg):
        previous, self.state = self.state, State(msg)
        self.publish_transform(msg)
        if previous is None:
            return
        dt = self.state.time - previous.time
        if dt <= 0.0:
            return
        dt = min(dt, 0.05)

        if self.mode == IDLE:
            if not self.auto_takeoff:
                return
            self.auto_takeoff = False   # only once, so that /land stays landed
            self.start_takeoff()

        velocity_sp, yaw_rate = self.velocity_setpoint(dt)
        if self.mode == IDLE:           # landed during this step
            self.wrench_pub.publish(Wrench())
            return

        body_rates = self.state.rotation.T @ self.state.angular_velocity
        thrust, torque = self.controller.update(
            self.state.rotation, self.state.velocity, body_rates,
            velocity_sp, self.yaw_sp, yaw_rate, dt)

        wrench = Wrench()
        wrench.force.z = thrust
        wrench.torque.x, wrench.torque.y, wrench.torque.z = (float(t) for t in torque)
        self.wrench_pub.publish(wrench)

    def velocity_setpoint(self, dt):
        """Turn the flight state and the last command into (world velocity, yaw rate)."""
        position = self.state.position
        command = np.zeros(4)
        if self.mode == FLYING and self.state.time - self.command_time < self.command_timeout:
            command = self.command

        climb = command[2]
        if self.mode == TAKEOFF:
            climb = 0.8
            if position[2] > self.takeoff_height - 0.1:
                self.height_sp = self.takeoff_height
                climb = 0.0
                self.set_mode(FLYING)
        elif self.mode == LANDING:
            climb = -0.5 if position[2] > 0.8 else -0.25
            self.detect_touchdown()

        # The height set-point moves with the climb command but never runs away from the drone.
        self.height_sp = float(np.clip(
            self.height_sp + climb * dt, position[2] - 0.5, position[2] + 0.5))
        vertical = climb + 1.5 * (self.height_sp - position[2])

        self.yaw_sp = wrap_angle(self.yaw_sp + command[3] * dt)

        if np.any(command[:2] != 0.0):
            self.hold_xy = None
            horizontal = (yaw_rotation(self.state.yaw) @ np.append(command[:2], 0.0))[:2]
        else:
            if self.hold_xy is None and np.linalg.norm(self.state.velocity[:2]) < 0.3:
                self.hold_xy = position[:2].copy()
            horizontal = np.zeros(2)
            if self.hold_xy is not None:
                horizontal = clamp_norm(1.0 * (self.hold_xy - position[:2]), 1.0)

        return np.append(horizontal, vertical), command[3]

    def detect_touchdown(self):
        """Motors off once the drone has been told to sink for a second but does not."""
        if self.height_sp < self.state.position[2] - 0.1 and abs(self.state.velocity[2]) < 0.05:
            self.landed_since = self.landed_since or self.state.time
            if self.state.time - self.landed_since > 1.0:
                self.controller.reset()
                self.set_mode(IDLE)
        else:
            self.landed_since = None

    def publish_transform(self, msg):
        if self.state.time - self.last_tf < 0.02:
            return
        self.last_tf = self.state.time
        transform = TransformStamped()
        transform.header.stamp = msg.header.stamp
        transform.header.frame_id = 'world'
        transform.child_frame_id = 'base_link'
        transform.transform.translation.x = msg.pose.pose.position.x
        transform.transform.translation.y = msg.pose.pose.position.y
        transform.transform.translation.z = msg.pose.pose.position.z
        transform.transform.rotation = msg.pose.pose.orientation
        self.tf_broadcaster.sendTransform(transform)


def main():
    run(FlightController)
