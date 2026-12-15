"""Detector, pixel projection and target filter."""

import math

import cv2
from drone_autonomy.geometry import DOWN_CAMERA_TO_BODY, pixel_to_plane, yaw_rotation
from drone_autonomy.target_filter import TargetFilter
from drone_autonomy.vision import VehicleDetector
import numpy as np
import pytest

SCALE = 70.0    # pixels per metre
RED, BLUE, DARK = (8, 8, 200), (180, 40, 25), (20, 13, 13)


def picture():
    image = np.full((480, 640, 3), (64, 120, 76), np.uint8)
    noise = np.random.default_rng(0).normal(0, 4, image.shape)
    return np.clip(image + noise, 0, 255).astype(np.uint8)


def draw_box(image, u, v, angle, length, width, color):
    box = cv2.boxPoints(((u, v), (length * SCALE, width * SCALE), math.degrees(angle)))
    cv2.fillPoly(image, [np.round(box).astype(np.int32)], color)


def draw_car(image, u, v, angle, color=RED):
    draw_box(image, u, v, angle, 1.8, 0.8, color)
    ahead = 0.33 * SCALE
    draw_box(image, u + ahead * math.cos(angle), v + ahead * math.sin(angle), angle,
             0.1, 0.6, DARK)


@pytest.mark.parametrize('angle', [0.0, 0.5, 1.2, 1.57, 2.5])
def test_finds_car(angle):
    image = picture()
    draw_car(image, 250, 200, angle)
    detection, _ = VehicleDetector().detect(image, SCALE)
    assert detection is not None and not detection.at_border
    assert math.hypot(detection.u - 250, detection.v - 200) < 4
    assert abs(math.sin(detection.angle - angle)) < 0.06


def test_ignores_decoys():
    image = picture()
    draw_car(image, 150, 120, 0.3, BLUE)
    cv2.circle(image, (400, 300), int(0.25 * SCALE), RED, -1)       # barrel
    draw_box(image, 560, 400, 0.6, 1.1, 0.5, RED)                   # barrel seen at an angle
    draw_box(image, 320, 420, 0.0, 4.0, 0.15, RED)                  # barrier
    assert VehicleDetector().detect(image, SCALE)[0] is None
    draw_car(image, 500, 120, 0.8)
    detection, _ = VehicleDetector().detect(image, SCALE)
    assert math.hypot(detection.u - 500, detection.v - 120) < 4


def test_rejects_wrong_size():
    image = picture()
    draw_car(image, 320, 240, 0.0)
    assert VehicleDetector().detect(image, SCALE * 2)[0] is None
    assert VehicleDetector().detect(image, SCALE / 2)[0] is None


def test_car_at_image_border():
    image = picture()
    draw_car(image, 10, 240, 0.0)
    detection, _ = VehicleDetector().detect(image, SCALE)
    assert detection is not None and detection.at_border and detection.score < 0.5


def test_pixel_projection_round_trip():
    camera = (381.0, 381.0, 320.5, 240.5)
    roll = np.array([[1, 0, 0], [0, math.cos(.2), -math.sin(.2)], [0, math.sin(.2), math.cos(.2)]])
    rotation = yaw_rotation(0.7) @ roll
    position, offset = np.array([3.0, -2.0, 6.0]), np.array([0.0, 0.0, -0.15])
    target = np.array([4.0, -1.0, 0.5])
    ray = (rotation @ DOWN_CAMERA_TO_BODY).T @ (target - position - rotation @ offset)
    pixel = (camera[0] * ray[0] / ray[2] + camera[2], camera[1] * ray[1] / ray[2] + camera[3])
    assert np.allclose(
        pixel_to_plane(pixel, camera, rotation, position, 0.5, offset), target[:2])


def test_image_top_is_forward():
    camera = (381.0, 381.0, 320.5, 240.5)
    x, y = pixel_to_plane(
        (320.5, 100.0), camera, np.eye(3), np.array([0, 0, 5.0]), 0.0, np.zeros(3))
    assert x > 0.5 and abs(y) < 1e-9


def test_filter_estimates_velocity_and_bridges_gap():
    rng = np.random.default_rng(1)
    tracker = TargetFilter()
    for t in np.arange(0, 4, 0.05):
        assert tracker.update((1.3 * t, 2.0) + rng.normal(0, 0.05, 2), t)
        assert tracker.confirmed == (t > 0.14)
    position, velocity = tracker.predict(6.0)
    assert np.allclose(velocity, (1.3, 0), atol=0.2)
    assert np.linalg.norm(position - (7.8, 2.0)) < 0.5
    assert not tracker.update((20.0, 20.0), 4.0)        # outlier
    assert tracker.update((7.8, 2.0), 6.0)              # seen again
