"""A* search on the obstacle map."""

import heapq
import math

import numpy as np

NEIGHBOURS = [(dx, dy, math.hypot(dx, dy))
              for dx in (-1, 0, 1) for dy in (-1, 0, 1) if (dx, dy) != (0, 0)]


def plan_path(grid, start, goal, min_clearance, comfort_clearance, comfort_weight=3.0):
    """
    Find a path from start to goal, both world (x, y).

    min_clearance      never closer to an obstacle than this
    comfort_clearance  getting closer than this costs extra, so paths keep their distance
                       when there is room

    Unknown space counts as free; the plan is repaired as soon as the lidar sees more.
    Returns an (N, 2) array of world points that ends exactly at the goal, or None.
    """
    start_cell = tuple(int(v) for v in grid.to_cell(start))
    goal_cell = tuple(int(v) for v in grid.to_cell(goal))
    if not (grid.contains(start_cell) and grid.contains(goal_cell)):
        return None

    clearance = grid.clearance
    shortage = np.clip(
        (comfort_clearance - clearance) / (comfort_clearance - min_clearance), 0.0, 1.0)
    cost = 1.0 + comfort_weight * shortage ** 2
    cost[clearance < min_clearance] = np.inf

    # A moving obstacle may have come too close: let the drone out of the forbidden zone.
    x, y = start_cell
    reach = int(math.ceil(min_clearance / grid.resolution)) + 1
    window = (slice(max(0, y - reach), y + reach + 1), slice(max(0, x - reach), x + reach + 1))
    if clearance[y, x] < min_clearance:
        escape = np.where(clearance[window] > 0.0, 20.0, np.inf)
        cost[window] = np.minimum(cost[window], escape)

    if not math.isfinite(cost[goal_cell[1], goal_cell[0]]):
        return None

    # Plain Python lists are much faster than numpy for single element access.
    cost = cost.tolist()
    size = grid.cells
    best = {start_cell: 0.0}
    parent = {start_cell: None}
    closed = set()
    queue = [(0.0, start_cell)]
    gx, gy = goal_cell
    while queue:
        _, cell = heapq.heappop(queue)
        if cell in closed:
            continue
        closed.add(cell)
        if cell == goal_cell:
            break
        cx, cy = cell
        here = best[cell]
        for dx, dy, length in NEIGHBOURS:
            nx, ny = cx + dx, cy + dy
            if not (0 <= nx < size and 0 <= ny < size):
                continue
            step = length * cost[ny][nx]
            if step == math.inf:
                continue
            total = here + step
            neighbour = (nx, ny)
            if total < best.get(neighbour, math.inf):
                best[neighbour] = total
                parent[neighbour] = cell
                heapq.heappush(
                    queue, (total + math.hypot(gx - nx, gy - ny), neighbour))
    if goal_cell not in closed:
        return None

    cells = []
    cell = goal_cell
    while cell is not None:
        cells.append(cell)
        cell = parent[cell]
    path = grid.to_world(np.array(cells[::-1]))
    path[-1] = goal
    return path
