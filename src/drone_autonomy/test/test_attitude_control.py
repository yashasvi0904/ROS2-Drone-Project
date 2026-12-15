"""Fly the controller on a simple rigid-body model."""

import math

from drone_autonomy.attitude_control import GRAVITY, VelocityAttitudeController
from drone_autonomy.geometry import wrap_angle, yaw_from_rotation
import numpy as np
import pytest


def skew(w):
    return np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])


def simulate(velocity_sp, yaw_sp=0.0, rotation=None, seconds=8.0, delay_steps=0):
    """Physics at 500 Hz, control at 100 Hz, optionally with a delayed command."""
    controller = VelocityAttitudeController()
    g = controller.gains
    inertia = np.diag(g.inertia)
    rotation = np.eye(3) if rotation is None else rotation
    velocity, rates = np.zeros(3), np.zeros(3)
    queue = [(0.0, np.zeros(3))] * (delay_steps + 1)
    max_tilt = 0.0
    dt = 0.002
    for step in range(int(seconds / dt)):
        if step % 5 == 0:
            queue.append(controller.update(
                rotation, velocity, rates, np.array(velocity_sp), yaw_sp, 0.0, 5 * dt))
            thrust, torque = queue[-1 - delay_steps]
        rates = rates + dt * np.linalg.solve(
            inertia, torque - np.cross(rates, inertia @ rates))
        angle = np.linalg.norm(rates) * dt
        if angle > 1e-12:
            k = skew(rates / np.linalg.norm(rates))
            rotation = rotation @ (
                np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k)
        velocity = velocity + dt * (
            rotation[:, 2] * thrust / g.mass - np.array([0, 0, GRAVITY]))
        max_tilt = max(max_tilt, math.acos(min(1.0, rotation[2, 2])))
    return velocity, rotation, rates, max_tilt


@pytest.mark.parametrize('velocity', [(0, 0, 0), (2, -1, 0), (0, 0, 1), (-3, 2, -0.5)])
def test_reaches_velocity(velocity):
    final, _, rates, max_tilt = simulate(velocity)
    assert np.allclose(final, velocity, atol=0.1)
    assert np.linalg.norm(rates) < 0.05
    assert max_tilt < math.radians(30)


def test_survives_30_ms_of_delay():
    final, _, rates, _ = simulate((2, 0, 0), delay_steps=3)
    assert np.allclose(final, (2, 0, 0), atol=0.1)
    assert np.linalg.norm(rates) < 0.05


def test_recovers_from_a_large_tilt():
    c, s = math.cos(1.0), math.sin(1.0)
    final, rotation, _, _ = simulate(
        (0, 0, 0), rotation=np.array([[1, 0, 0], [0, c, -s], [0, s, c]]))
    assert rotation[2, 2] > 0.999
    assert np.allclose(final, 0, atol=0.1)


def test_turns_to_heading():
    _, rotation, _, _ = simulate((0, 0, 0), yaw_sp=2.0)
    assert abs(wrap_angle(yaw_from_rotation(rotation) - 2.0)) < 0.03
