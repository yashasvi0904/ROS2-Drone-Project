"""
Keeps the drone above the detected vehicle.

Subscribes  /vehicle/detection, /down_camera/camera_info, /odom, /flight_state
Publishes   /cmd_vel, /follow_state (std_msgs/String),
            /vehicle/estimate (geometry_msgs/PoseStamped), estimated position and heading

States
    SEARCH  no target: fly a growing spiral around the place where it was last seen
    TRACK   target visible: match its estimated velocity and close the distance
    COAST   target hidden for a moment: keep flying along the predicted path
"""

from collections import deque
import math

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String
from vision_msgs.msg import Detection2D

from drone_autonomy.geometry import clamp_norm, pixel_to_plane, wrap_angle
from drone_autonomy.node_utils import LATCHED, run, State, stamp_to_seconds
from drone_autonomy.target_filter import TargetFilter

CAMERA_OFFSET = (0.0, 0.0, -0.15)   # must match drone.urdf.xacro
CAR_PLANE = 0.55                    # height of the visible red surface [m]

SEARCH, TRACK, COAST = 'SEARCH', 'TRACK', 'COAST'


class VehicleFollower(Node):
    """Estimates where the car is and steers the drone after it, 20 times per second."""

    def __init__(self):
        super().__init__('vehicle_follower')
        self.height = self.declare_parameter('follow_height', 6.0).value
        self.search_height = self.declare_parameter('search_height', 8.0).value
        self.max_speed = self.declare_parameter('max_speed', 3.5).value
        self.position_gain = self.declare_parameter('position_gain', 1.0).value
        self.coast_time = self.declare_parameter('coast_time', 6.0).value
        self.search_speed = self.declare_parameter('search_speed', 2.0).value
        self.search_radius = self.declare_parameter('max_search_radius', 14.0).value

        self.filter = TargetFilter()        # the car being followed
        self.candidate = TargetFilter()     # something car-like seen elsewhere
        self.mode = None
        self.camera = None
        self.states = deque(maxlen=100)     # one second of odometry, to match image stamps
        self.flying = False
        self.search_center = None
        self.search_angle = 0.0
        self.last_time = None

        self.command_pub = self.create_publisher(Twist, 'cmd_vel', 1)
        self.mode_pub = self.create_publisher(String, 'follow_state', 10)
        self.estimate_pub = self.create_publisher(PoseStamped, 'vehicle/estimate', 10)
        self.create_subscription(Detection2D, 'vehicle/detection', self.on_detection, 10)
        self.create_subscription(
            CameraInfo, 'down_camera/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(String, 'flight_state', self.on_flight_state, LATCHED)
        self.create_timer(0.05, self.on_timer)

    def on_info(self, msg):
        self.camera = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def on_odom(self, msg):
        self.states.append(State(msg))

    def on_flight_state(self, msg):
        self.flying = msg.data == 'FLYING'

    def on_detection(self, msg):
        """Pixel -> ground position -> Kalman filter."""
        if self.camera is None or not self.states:
            return
        # A car cut off by the image border gets a low score. That is good enough to keep
        # following it, but not to start: anything red at the border could look like that.
        score = msg.results[0].hypothesis.score if msg.results else 0.0
        partial = score < 0.5
        if partial and not self.filter.confirmed:
            return
        # The drone tilts and moves, so use its pose at the moment the picture was taken.
        stamp = stamp_to_seconds(msg.header.stamp)
        state = min(self.states, key=lambda s: abs(s.time - stamp))
        center = msg.bbox.center.position
        position = pixel_to_plane(
            (center.x, center.y), self.camera, state.rotation, state.position,
            CAR_PLANE, CAMERA_OFFSET)
        if position is None:
            return
        # The less it looks like a whole car, the less exact is its centre: partly hidden
        # cars (image border, bridge) would otherwise disturb the speed estimate.
        noise = 0.08 + 0.8 * (1.0 - score)
        accepted = self.filter.update(position, stamp, noise)
        if accepted or partial:
            return
        # A whole car, but not where it should be. If that keeps happening we are wrong about
        # the position (or followed the wrong thing), so switch over.
        if not self.candidate.update(position, stamp, noise):
            self.candidate.reset()
            self.candidate.update(position, stamp, noise)
        if self.candidate.confirmed:
            self.get_logger().info('Switching to the car at x=%.1f y=%.1f' % tuple(position))
            self.filter, self.candidate = self.candidate, TargetFilter()

    def set_mode(self, mode):
        if mode != self.mode:
            self.get_logger().info('%s -> %s' % (self.mode or 'START', mode))
            self.mode = mode
        self.mode_pub.publish(String(data=mode))

    def on_timer(self):
        if not self.flying or not self.states:
            return
        state = self.states[-1]
        dt = 0.0 if self.last_time is None else max(0.0, state.time - self.last_time)
        self.last_time = state.time

        if self.filter.initialized:
            age = state.time - self.filter.last_measurement
            if not self.filter.confirmed:
                if age > 1.0:
                    self.filter.reset()         # a false alarm
            elif age > self.coast_time:
                self.search_center = self.filter.predict(state.time)[0]
                self.filter.reset()

        if self.filter.confirmed:
            self.set_mode(TRACK if age < 0.5 else COAST)
            self.follow(state)
        else:
            if self.mode != SEARCH:
                self.search_angle = 0.0
                if self.search_center is None:
                    self.search_center = state.position[:2].copy()
            self.set_mode(SEARCH)
            self.search(state, dt)

    def follow(self, state):
        """Fly with the car (feed-forward) and correct the remaining distance (feedback)."""
        target, target_velocity = self.filter.predict(state.time)
        offset = target - state.position[:2]
        velocity = target_velocity + self.position_gain * offset

        # Turn with the car once its direction is clear.
        yaw_rate = 0.0
        heading = state.yaw
        if np.linalg.norm(target_velocity) > 0.4:
            heading = math.atan2(target_velocity[1], target_velocity[0])
            yaw_rate = float(np.clip(1.0 * wrap_angle(heading - state.yaw), -0.8, 0.8))
        self.send(state, velocity, self.height, yaw_rate)
        self.publish_estimate(state, target, heading)

    def search(self, state, dt):
        """Archimedean spiral around the last known position, 5 m between the turns."""
        pitch = 5.0 / (2.0 * math.pi)
        radius = pitch * self.search_angle
        if radius > self.search_radius:
            self.search_angle = radius = 0.0
        point = self.search_center + radius * np.array(
            [math.cos(self.search_angle), math.sin(self.search_angle)])
        offset = point - state.position[:2]
        # Move the point along the spiral only while the drone keeps up with it.
        if np.linalg.norm(offset) < 2.5:
            self.search_angle += self.search_speed * dt / max(radius, 2.0)
        self.send(state, clamp_norm(offset, self.search_speed), self.search_height, 0.0)

    def send(self, state, velocity_world, height, yaw_rate):
        velocity = clamp_norm(velocity_world, self.max_speed)
        c, s = math.cos(state.yaw), math.sin(state.yaw)
        command = Twist()
        command.linear.x = float(c * velocity[0] + s * velocity[1])
        command.linear.y = float(-s * velocity[0] + c * velocity[1])
        command.linear.z = float(np.clip(height - state.position[2], -1.0, 1.0))
        command.angular.z = yaw_rate
        self.command_pub.publish(command)

    def publish_estimate(self, state, target, heading):
        msg = PoseStamped()
        msg.header.frame_id = 'world'
        msg.header.stamp.sec = int(state.time)
        msg.header.stamp.nanosec = int((state.time % 1.0) * 1e9)
        msg.pose.position.x, msg.pose.position.y = float(target[0]), float(target[1])
        msg.pose.orientation.z = math.sin(heading / 2.0)
        msg.pose.orientation.w = math.cos(heading / 2.0)
        self.estimate_pub.publish(msg)


def main():
    run(VehicleFollower)
