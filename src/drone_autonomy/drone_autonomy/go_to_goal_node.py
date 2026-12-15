"""
Go-to-goal navigation with lidar obstacle avoidance.

Subscribes  /goal_pose (geometry_msgs/PoseStamped), /odom, /scan, /flight_state
Publishes   /cmd_vel, /goal_reached (std_msgs/Bool), /navigation_status (std_msgs/String),
            /planned_path (nav_msgs/Path), /map (nav_msgs/OccupancyGrid),
            /goal_marker (visualization_msgs/Marker)

A new goal can be sent at any time, also while flying to another one. Goals with z = 0, like
those from the RViz "2D Goal Pose" button, use the cruise height.
"""

from array import array
import math

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker

from drone_autonomy.avoidance import NavigationConfig, Navigator, NO_PATH
from drone_autonomy.geometry import clamp_norm, wrap_angle
from drone_autonomy.node_utils import declare_dataclass, LATCHED, run, stamp_to_seconds, State
from drone_autonomy.obstacle_map import OCCUPIED, scan_to_points

LIDAR_OFFSET = (0.0, 0.0, 0.08)     # must match drone.urdf.xacro


class GoToGoal(Node):
    """Sends one velocity command for every lidar scan."""

    def __init__(self):
        super().__init__('go_to_goal')
        self.navigator = Navigator(declare_dataclass(self, NavigationConfig()))
        self.cruise_height = self.declare_parameter('cruise_height', 2.0).value
        self.goal_tolerance = self.declare_parameter('goal_tolerance', 0.25).value
        self.max_accel = self.declare_parameter('max_accel', 3.0).value
        self.give_up_time = self.declare_parameter('give_up_time', 10.0).value
        # Optional mission: [x0, y0, z0, x1, y1, z1, ...], flown before any other goal.
        waypoints = self.declare_parameter('waypoints', [0.0]).value
        self.loop = self.declare_parameter('loop', False).value
        self.mission = [tuple(waypoints[i:i + 3]) for i in range(0, len(waypoints) - 2, 3)]

        self.state = None
        self.flying = False
        self.goal = None
        self.path_seen = None           # last time there was a way to the goal
        self.velocity = np.zeros(2)
        self.last_scan = None
        self.last_map = 0.0

        self.command_pub = self.create_publisher(Twist, 'cmd_vel', 1)
        self.reached_pub = self.create_publisher(Bool, 'goal_reached', LATCHED)
        self.status_pub = self.create_publisher(String, 'navigation_status', 10)
        self.path_pub = self.create_publisher(Path, 'planned_path', 10)
        self.map_pub = self.create_publisher(OccupancyGrid, 'map', LATCHED)
        self.marker_pub = self.create_publisher(Marker, 'goal_marker', LATCHED)
        self.create_subscription(PoseStamped, 'goal_pose', self.on_goal, 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, 'flight_state', self.on_flight_state, LATCHED)

    def on_odom(self, msg):
        self.state = State(msg)

    def on_flight_state(self, msg):
        self.flying = msg.data == 'FLYING'

    def on_goal(self, msg):
        p = msg.pose.position
        if not all(math.isfinite(value) for value in (p.x, p.y, p.z)):
            self.get_logger().warn('Ignoring a goal that is not finite')
            return
        self.mission = []               # an explicit goal replaces the mission
        self.set_goal((p.x, p.y, p.z))

    def set_goal(self, goal):
        x, y, z = goal
        self.goal = np.array([x, y, z if z > 0.3 else self.cruise_height])
        self.path_seen = None
        self.navigator.new_goal()
        self.reached_pub.publish(Bool(data=False))
        self.publish_goal_marker()
        self.get_logger().info('New goal: x=%.2f y=%.2f z=%.2f' % tuple(self.goal))

    def stop(self):
        """Zero command: the flight controller holds the position."""
        self.velocity = np.zeros(2)
        self.command_pub.publish(Twist())

    def hover(self, state, obstacles):
        """Without a goal: stay put, but make room for obstacles that come closer."""
        dodge = self.navigator.limit_approach(np.zeros(2), obstacles)
        if dodge.any():
            self.velocity = dodge
            self.send_command(state, 0.0)
        elif self.velocity.any():
            self.stop()

    def on_scan(self, scan):
        """Main loop. No scans means no commands, and then the drone just hovers."""
        if self.state is None or not self.flying:
            return
        now = stamp_to_seconds(scan.header.stamp)
        dt = 0.0 if self.last_scan is None else min(now - self.last_scan, 0.2)
        self.last_scan = now
        state = self.state
        if abs(now - state.time) > 0.5:
            self.get_logger().warn('Odometry is late, holding position',
                                   throttle_duration_sec=2.0)
            self.stop()
            return

        ends, is_hit = scan_to_points(
            scan.ranges, scan.angle_min, scan.angle_increment, state.rotation, LIDAR_OFFSET,
            state.position[2], scan.range_min, min(scan.range_max, 8.0))
        self.navigator.add_scan(state.position, ends, is_hit)
        if now - self.last_map > 1.0:
            self.last_map = now
            self.publish_map(scan.header.stamp)

        if self.goal is None and self.mission:
            self.set_goal(self.mission[0])
        if self.goal is None:
            self.hover(state, ends[is_hit])
            return

        offset = self.goal - state.position
        if np.linalg.norm(offset[:2]) < self.goal_tolerance and abs(offset[2]) < 0.3:
            self.finish_goal('Goal reached', True)
            return

        wanted, status = self.navigator.update(
            state.position[:2], self.goal[:2], ends[is_hit], now)
        if status != NO_PATH or self.path_seen is None:
            self.path_seen = now
        elif now - self.path_seen > self.give_up_time:
            self.finish_goal('No way to the goal, giving up', False)
            return

        self.velocity = self.velocity + clamp_norm(wanted - self.velocity, self.max_accel * dt)
        self.send_command(state, offset[2])
        self.status_pub.publish(String(data=status))
        self.publish_path(scan.header.stamp)

    def send_command(self, state, height_error):
        """World velocity to heading-frame command, and turn towards the flight direction."""
        c, s = math.cos(state.yaw), math.sin(state.yaw)
        command = Twist()
        command.linear.x = float(c * self.velocity[0] + s * self.velocity[1])
        command.linear.y = float(-s * self.velocity[0] + c * self.velocity[1])
        command.linear.z = float(np.clip(height_error, -0.8, 0.8))
        if np.linalg.norm(self.velocity) > 0.3:
            course = math.atan2(self.velocity[1], self.velocity[0])
            command.angular.z = float(np.clip(1.5 * wrap_angle(course - state.yaw), -1.0, 1.0))
        self.command_pub.publish(command)

    def finish_goal(self, text, reached):
        self.get_logger().info('%s: x=%.2f y=%.2f z=%.2f' % (text, *self.goal))
        self.stop()
        self.goal = None
        self.reached_pub.publish(Bool(data=reached))
        if self.mission:
            done = self.mission.pop(0)
            if self.loop:
                self.mission.append(done)

    # ---------------------------------------------------------------- for RViz

    def publish_goal_marker(self):
        marker = Marker()
        marker.header.frame_id = 'world'
        marker.ns = 'goal'
        marker.type = Marker.SPHERE
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = (
            float(v) for v in self.goal)
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = 0.5
        marker.color.g, marker.color.a = 1.0, 0.9
        self.marker_pub.publish(marker)

    def publish_path(self, stamp):
        path = Path()
        path.header.frame_id = 'world'
        path.header.stamp = stamp
        for x, y in [] if self.navigator.path is None else self.navigator.path:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.position.z = float(self.goal[2])
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.path_pub.publish(path)

    def publish_map(self, stamp):
        grid = self.navigator.map
        msg = OccupancyGrid()
        msg.header.frame_id = 'world'
        msg.header.stamp = stamp
        msg.info.resolution = float(grid.resolution)
        msg.info.width = msg.info.height = grid.cells
        msg.info.origin.position.x, msg.info.origin.position.y = (float(v) for v in grid.origin)
        msg.info.origin.orientation.w = 1.0
        values = np.full(grid.score.shape, -1, dtype=np.int8)       # unknown
        values[grid.score < 0] = 0
        values[grid.score >= OCCUPIED] = 100
        msg.data = array('b', values.tobytes())
        self.map_pub.publish(msg)


def main():
    run(GoToGoal)
