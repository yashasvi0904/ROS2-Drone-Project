"""Run the planner in a small 2D world with a simulated lidar."""

import math

from drone_autonomy.avoidance import Navigator, NO_PATH
from drone_autonomy.geometry import clamp_norm
from drone_autonomy.obstacle_map import ObstacleMap, scan_to_points
import numpy as np

ANGLES = np.linspace(-math.pi, math.pi, 360, endpoint=False)


def wall(x0, y0, x1, y1):
    """Sample a wall as small discs, 0.1 m apart."""
    count = max(2, int(math.hypot(x1 - x0, y1 - y0) / 0.1))
    return [(x, y, 0.1) for x, y in zip(np.linspace(x0, x1, count), np.linspace(y0, y1, count))]


def scan(position, discs):
    """End points of 360 rays, and which of them hit something."""
    discs = np.asarray(discs, dtype=float).reshape(-1, 3)
    relative = discs[:, :2] - position
    directions = np.stack((np.cos(ANGLES), np.sin(ANGLES)), axis=1)
    along = directions @ relative.T
    across = np.abs(directions[:, :1] * relative[:, 1] - directions[:, 1:] * relative[:, 0])
    hit = (along > 0) & (across < discs[:, 2])
    depth = along - np.sqrt(np.maximum(discs[:, 2] ** 2 - across ** 2, 0.0))
    ranges = np.where(hit, depth, np.inf).min(axis=1, initial=np.inf)
    is_hit = ranges < 8.0
    return directions * np.minimum(ranges, 8.0)[:, None], is_hit


def fly(goal, discs_at, seconds=120.0):
    """Point-mass drone with limited acceleration. Returns (reached, clearance, statuses)."""
    navigator = Navigator()
    position, velocity = np.zeros(2), np.zeros(2)
    goal = np.asarray(goal, dtype=float)
    clearance, statuses, dt = math.inf, set(), 1.0 / 15.0
    for step in range(int(seconds / dt)):
        discs = np.asarray(discs_at(step * dt), dtype=float).reshape(-1, 3)
        ends, is_hit = scan(position, discs)
        navigator.add_scan(position, ends, is_hit)
        wanted, status = navigator.update(position, goal, ends[is_hit], step * dt)
        statuses.add(status)
        velocity = velocity + clamp_norm(wanted - velocity, 2.5 * dt)
        position = position + velocity * dt
        if len(discs):
            distance = np.linalg.norm(discs[:, :2] - position, axis=1) - discs[:, 2]
            clearance = min(clearance, distance.min())
        if np.linalg.norm(goal - position) < 0.25:
            return True, clearance, statuses
    return False, clearance, statuses


def test_open_space():
    assert fly((10, 3), lambda t: [])[0]


def test_single_pillar_straight_ahead():
    reached, clearance, _ = fly((10, 0), lambda t: [(5, 0, 0.4)])
    assert reached and clearance > 0.5


def test_pillar_forest():
    rng = np.random.default_rng(3)
    for _ in range(10):
        pillars = [(x + rng.uniform(-.4, .4), y + rng.uniform(-.4, .4), 0.35)
                   for x in (3, 6.2, 9.4) for y in (-4.5, -1.5, 1.5, 4.5)]
        reached, clearance, _ = fly((13, 0), lambda t: pillars)
        assert reached and clearance > 0.5


def test_gap_in_wall():
    discs = wall(5, -8, 5, 1) + wall(5, 3.5, 5, 8)
    reached, clearance, _ = fly((10, 0), lambda t: discs)
    assert reached and clearance > 0.5


def test_escapes_dead_end():
    trap = wall(7, -2.5, 7, 2.5) + wall(4, 2.5, 7, 2.5) + wall(4, -2.5, 7, -2.5)
    reached, clearance, _ = fly((12, 0), lambda t: trap, seconds=60.0)
    assert reached and clearance > 0.5


def test_goal_inside_closed_room():
    room = wall(5, -2, 5, 2) + wall(9, -2, 9, 2) + wall(5, 2, 9, 2) + wall(5, -2, 9, -2)
    reached, clearance, statuses = fly((7, 0), lambda t: room, seconds=60.0)
    assert not reached and clearance > 0.5
    assert NO_PATH in statuses


def test_map_forgets_moved_obstacle():
    grid = ObstacleMap(size=20.0)
    for x in [4.0] * 10 + [-4.0] * 10:
        grid.add_scan(np.zeros(2), *scan(np.zeros(2), [(x, 0, 0.4)]))
    assert grid.clearance_at((3.6, 0.0))[0] > 3.0
    assert grid.clearance_at((-3.6, 0.0))[0] < 0.3


def test_moving_pillar():
    """Cross the track of a pillar that moves sideways, at different moments."""
    for phase in np.linspace(0, 24, 20, endpoint=False):
        def pillar(t, phase=phase):
            return [(5, 3 - abs((0.5 * (t + phase)) % 12 - 6), 0.35)]
        reached, clearance, _ = fly((10, 0), pillar)
        assert reached and clearance > 0.6


def test_backs_off_from_approaching_pillar():
    navigator = Navigator()
    for distance in (3.0, 1.5, 0.9, 0.6):
        obstacles = np.array([[distance, 0.0]])
        velocity = navigator.limit_approach(np.array([1.5, 0.3]), obstacles)
        assert abs(velocity[1] - 0.3) < 0.01        # sideways motion is free
        assert velocity[0] <= 1.5
        assert (velocity[0] < 0.0) == (distance < 0.85)


def test_tilted_scan():
    pitch = math.radians(20)
    c, s = math.cos(pitch), math.sin(pitch)
    nose_down = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    ranges = np.full(360, np.inf)
    ranges[180] = 2.0 / s       # straight ahead, hits the ground from 2 m height
    ranges[90] = 3.0            # wall on the right
    ends, is_hit = scan_to_points(ranges, -math.pi, math.radians(1), nose_down,
                                  (0, 0, 0.08), 2.0, 0.2, 8.0)
    assert list(np.flatnonzero(is_hit)) == [90]
    assert np.allclose(ends[90], (0.03, -3.0), atol=0.05)
    # Ahead and behind, the beams leave the flight level long before the maximum range.
    assert np.linalg.norm(ends[180]) < 2.0 and np.linalg.norm(ends[0]) < 2.0
