"""Boilerplate shared by all nodes."""

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile

from drone_autonomy.geometry import rotation_from_quaternion, yaw_from_rotation

# Late subscribers still receive the last message.
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def stamp_to_seconds(stamp):
    """Convert a builtin_interfaces/Time to float seconds."""
    return stamp.sec + stamp.nanosec * 1e-9


class State:
    """Pose and velocity taken from an Odometry message (world frame)."""

    def __init__(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        v, w = msg.twist.twist.linear, msg.twist.twist.angular
        self.time = stamp_to_seconds(msg.header.stamp)
        self.position = np.array([p.x, p.y, p.z])
        self.rotation = rotation_from_quaternion(q.x, q.y, q.z, q.w)
        self.yaw = yaw_from_rotation(self.rotation)
        self.velocity = np.array([v.x, v.y, v.z])
        self.angular_velocity = np.array([w.x, w.y, w.z])


def declare_dataclass(node, config):
    """Expose every field of a config dataclass as a ROS parameter and fill it in."""
    for name, default in vars(config).items():
        setattr(config, name, node.declare_parameter(name, default).value)
    return config


def run(node_class):
    """Spin one node until Ctrl+C."""
    rclpy.init()
    node = node_class()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
