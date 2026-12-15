"""Small rotation and camera helpers shared by the nodes."""

import math

import numpy as np


def wrap_angle(angle):
    """Wrap an angle (or an array of angles) to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def clamp_norm(vector, limit):
    """Shorten a vector to the given length, keeping its direction."""
    norm = float(np.linalg.norm(vector))
    return vector * (limit / norm) if norm > limit else vector


def rotation_from_quaternion(x, y, z, w):
    """Return the 3x3 rotation matrix of a unit quaternion (body to world)."""
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def yaw_from_rotation(rotation):
    """Heading of the body x axis."""
    return math.atan2(rotation[1, 0], rotation[0, 0])


def yaw_rotation(yaw):
    """Rotation matrix for a pure heading change."""
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


# Optical axes (x right, y down, z forward) of a camera that looks straight down with the top
# of its image towards the front of the drone, written in body axes (x forward, y left, z up).
DOWN_CAMERA_TO_BODY = np.array([
    [0.0, -1.0, 0.0],
    [-1.0, 0.0, 0.0],
    [0.0, 0.0, -1.0],
])


def pixel_to_plane(pixel, camera, rotation, position, plane_z, camera_offset):
    """
    Intersect the viewing ray of a pixel with a horizontal plane.

    pixel          (u, v) in the image
    camera         (fx, fy, cx, cy)
    rotation       body-to-world rotation of the drone
    position       drone position in the world
    plane_z        height of the plane in the world
    camera_offset  camera position in the body frame

    Returns the world (x, y), or None when the ray does not point down at the plane.
    """
    fx, fy, cx, cy = camera
    ray_optical = np.array([(pixel[0] - cx) / fx, (pixel[1] - cy) / fy, 1.0])
    ray_world = rotation @ DOWN_CAMERA_TO_BODY @ ray_optical
    origin = np.asarray(position) + rotation @ np.asarray(camera_offset)
    if ray_world[2] > -0.1 or origin[2] <= plane_z:
        return None
    scale = (plane_z - origin[2]) / ray_world[2]
    return (origin + scale * ray_world)[:2]
