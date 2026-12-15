"""
Go-to-goal navigation with obstacle avoidance, independent of ROS.

Three layers, from slow to fast:

1. ObstacleMap  remembers what the lidar has seen,
2. A*           replans the path twice per second, or at once when it becomes blocked,
3. safety       uses the newest scan only: limits how fast the drone may approach anything,
                and backs off from things that come too close, for example because they move.
"""

from dataclasses import dataclass
import math

import numpy as np

from drone_autonomy.geometry import clamp_norm
from drone_autonomy.obstacle_map import ObstacleMap
from drone_autonomy.path_planner import plan_path

CLEAR, AVOIDING, NO_PATH = 'CLEAR', 'AVOIDING', 'NO_PATH'


@dataclass
class NavigationConfig:
    """
    Tuning values in metres and seconds.

    Distances are measured from the centre of the drone; its rotor tips reach 0.5 m.
    """

    min_clearance: float = 0.95         # planned distance from drone centre to obstacles
    comfort_clearance: float = 1.5      # preferred distance when there is room
    max_speed: float = 1.5
    goal_gain: float = 0.8
    look_ahead: float = 2.5             # how far along the path to aim
    replan_period: float = 0.5
    safe_distance: float = 0.85         # no approach at all below this distance
    approach_gain: float = 1.5          # approach speed per metre outside the safe distance
    retreat_gain: float = 5.0           # retreat speed per metre inside of it
    map_size: float = 60.0
    map_resolution: float = 0.2


class Navigator:
    """Produces a safe world-frame velocity towards the goal."""

    def __init__(self, config=None):
        self.config = config or NavigationConfig()
        self.map = None
        self.new_goal()

    def new_goal(self):
        """Drop the current path. The map is kept."""
        self.path = None
        self.planned_at = -math.inf

    def add_scan(self, position, ends, is_hit):
        """Merge a lidar scan. The map is centred on the first position."""
        if self.map is None:
            self.map = ObstacleMap(
                self.config.map_size, self.config.map_resolution, position[:2])
        self.map.add_scan(position, ends, is_hit)

    def update(self, position, goal, obstacles, now):
        """
        Compute one velocity command.

        position, goal  world (x, y)
        obstacles       (N, 2) obstacle points of the newest scan, relative to the drone
        now             time [s]

        Returns (velocity (2,), status).
        """
        cfg = self.config
        if now - self.planned_at >= cfg.replan_period or self.path_blocked():
            self.path = plan_path(
                self.map, position, goal, cfg.min_clearance, cfg.comfort_clearance)
            self.planned_at = now
        if self.path is None:
            return self.limit_approach(np.zeros(2), obstacles), NO_PATH

        aim = self.aim_point(position)
        direction = (aim - position) / max(float(np.linalg.norm(aim - position)), 1e-6)
        to_goal = goal - position
        goal_distance = max(float(np.linalg.norm(to_goal)), 1e-6)
        wanted = min(cfg.max_speed, cfg.goal_gain * goal_distance) * direction
        velocity = self.limit_approach(wanted, obstacles)

        undisturbed = np.linalg.norm(velocity - wanted) < 0.05
        straight = direction @ to_goal / goal_distance > 0.97
        return velocity, CLEAR if straight and undisturbed else AVOIDING

    def path_blocked(self):
        """Check the rest of the path against the newest map."""
        if self.path is None:
            return False
        # The first metre may be inside the safety zone while the drone is leaving it.
        ahead = self.path[int(1.0 / self.map.resolution):]
        return bool(len(ahead)) and self.map.clearance_at(ahead).min() < (
            self.config.min_clearance - self.map.resolution)

    def aim_point(self, position):
        """Farthest path point within the look-ahead that can be reached in a straight line."""
        cfg = self.config
        distances = np.linalg.norm(self.path - position, axis=1)
        nearest = int(np.argmin(distances))
        self.path = self.path[nearest:]
        distances = distances[nearest:]
        aim = self.path[min(1, len(self.path) - 1)]
        here = float(self.map.clearance_at(position)[0])
        for point, distance in zip(self.path[1:], distances[1:]):
            if distance > cfg.look_ahead:
                break
            # Cutting a corner must not bring the drone closer to obstacles than the plan.
            needed = min(cfg.min_clearance, here, float(self.map.clearance_at(point)[0]))
            if self.map.segment_clearance(position, point) < needed - 1e-3:
                break
            aim = point
        return aim

    def limit_approach(self, velocity, obstacles):
        """
        Make a velocity safe with respect to the newest scan.

        For every obstacle point, the speed towards it may not exceed gain * (distance -
        safe_distance). Far away this allows full speed, then it brakes smoothly to zero, and
        inside the safe distance it becomes negative: the drone has to move away. Motion along
        an obstacle is not affected.
        """
        cfg = self.config
        ranges = np.linalg.norm(obstacles, axis=1)
        near = np.flatnonzero(ranges < cfg.safe_distance + cfg.max_speed / cfg.approach_gain)
        velocity = np.array(velocity, dtype=float)
        # From far to near, so that the closest obstacle has the last word.
        for i in near[np.argsort(-ranges[near])]:
            towards = obstacles[i] / max(ranges[i], 1e-3)
            margin = ranges[i] - cfg.safe_distance
            limit = margin * (cfg.approach_gain if margin > 0.0 else cfg.retreat_gain)
            excess = velocity @ towards - limit
            if excess > 0.0:
                velocity -= excess * towards
        return clamp_norm(velocity, cfg.max_speed)
