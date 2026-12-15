"""
Occupancy grid built from lidar scans while flying.

Every cell holds a score: scans raise it where a beam ends and lower it where beams pass
through. Walls stay remembered after they leave the field of view, and cells that a moving
obstacle has left are cleared again.
"""

import math

import cv2
import numpy as np

HIT, PASS, LIMIT = 30, 10, 90      # score steps and bound
OCCUPIED = 25                      # one clean hit is enough to react


def scan_to_points(ranges, angle_min, angle_increment, rotation, sensor_offset,
                   height, range_min, range_max, band=0.6, ground_clearance=0.3):
    """
    Convert a scan to end points relative to the drone, in world axes.

    The lidar tilts with the drone, so at speed beams point above walls or into the ground. A
    beam only counts while it stays within `band` of the flight level and off the ground.

    Returns (ends (N, 2), is_hit (N,)): where each beam stops being useful, and whether there
    is an obstacle at that point.
    """
    ranges = np.asarray(ranges, dtype=float)
    angles = angle_min + angle_increment * np.arange(len(ranges))
    directions = rotation @ np.stack((np.cos(angles), np.sin(angles), np.zeros_like(angles)))
    offset = rotation @ np.asarray(sensor_offset, dtype=float)

    slope = directions[2]
    up = band / np.maximum(slope, 1e-6)
    down = min(band, max(height - ground_clearance, 0.0)) / np.maximum(-slope, 1e-6)
    useful = np.minimum(np.minimum(up, down), range_max)

    is_hit = np.isfinite(ranges) & (ranges > range_min) & (ranges < useful)
    length = np.where(is_hit, ranges, useful)
    # Below range_min the sensor is blind: do not declare that direction free.
    length = np.where(ranges <= range_min, 0.0, length)
    return (directions[:2] * length + offset[:2, None]).T, is_hit


class ObstacleMap:
    """Square grid in the world frame. Cell [row, column] is [y, x]."""

    def __init__(self, size=60.0, resolution=0.2, center=(0.0, 0.0)):
        self.resolution = resolution
        self.cells = int(round(size / resolution))
        self.origin = np.asarray(center, dtype=float) - 0.5 * self.cells * resolution
        self.score = np.zeros((self.cells, self.cells), dtype=np.int16)
        self.clearance = np.full(self.score.shape, np.inf, dtype=np.float32)

    def to_cell(self, points):
        """World (x, y) to (column, row), not limited to the map."""
        return np.floor((np.asarray(points) - self.origin) / self.resolution).astype(int)

    def to_world(self, cells):
        """Centre of (column, row) cells in the world."""
        return self.origin + (np.asarray(cells) + 0.5) * self.resolution

    def contains(self, cells):
        """Check whether (column, row) cells are inside the map."""
        cells = np.asarray(cells)
        return np.all((cells >= 0) & (cells < self.cells), axis=-1)

    def add_scan(self, position, ends, is_hit):
        """Merge one scan taken at `position` and refresh the clearance grid."""
        world = np.asarray(position)[:2] + ends
        cells = self.to_cell(world)

        # The area seen by the scan is a star-shaped polygon: draw it to get all free cells.
        seen = np.zeros(self.score.shape, dtype=np.uint8)
        cv2.fillPoly(seen, [cells.astype(np.int32)], 1)
        hits = cells[is_hit]
        hits = hits[self.contains(hits)]
        seen[hits[:, 1], hits[:, 0]] = 0
        self.score[seen > 0] -= PASS
        occupied = np.unique(hits, axis=0)
        self.score[occupied[:, 1], occupied[:, 0]] += HIT
        np.clip(self.score, -LIMIT // 3, LIMIT, out=self.score)
        self.update_clearance()

    def update_clearance(self):
        """Distance in metres from every cell to the nearest occupied cell."""
        free = (self.score < OCCUPIED).astype(np.uint8)
        if free.all():
            self.clearance.fill(np.inf)
        else:
            self.clearance = cv2.distanceTransform(
                free, cv2.DIST_L2, cv2.DIST_MASK_PRECISE) * self.resolution

    def clearance_at(self, points):
        """Clearance at world points. Outside the map it is zero."""
        cells = np.atleast_2d(self.to_cell(points))
        inside = self.contains(cells)
        result = np.zeros(len(cells))
        result[inside] = self.clearance[cells[inside, 1], cells[inside, 0]]
        return result

    def segment_clearance(self, start, end):
        """Smallest clearance along a straight line."""
        length = float(np.linalg.norm(np.asarray(end) - start))
        steps = np.linspace(0.0, 1.0, max(2, int(math.ceil(length / (0.5 * self.resolution)))))
        return float(self.clearance_at(
            np.asarray(start) + steps[:, None] * (np.asarray(end) - start)).min())
