"""
Cascaded quadrotor controller: velocity -> tilt -> body torque.

The outer loop turns a velocity error into a wanted acceleration. Gravity is added and the
result is the thrust vector the drone needs, which also fixes how it has to tilt. The inner
loop turns the tilt error into body torques (geometric controller on the rotation matrix, so
there are no Euler angle singularities).
"""

from dataclasses import dataclass, field
import math

import numpy as np

from drone_autonomy.geometry import clamp_norm

GRAVITY = 9.81


@dataclass
class Gains:
    """Physical constants and gains. Torque gains are per unit of inertia."""

    mass: float = 1.552
    inertia: tuple = (0.0117, 0.0117, 0.0219)
    velocity_p: float = 2.5
    velocity_i: float = 0.6
    climb_p: float = 4.0
    climb_i: float = 1.0
    attitude_p: tuple = (70.0, 70.0, 12.0)
    attitude_d: tuple = (15.0, 15.0, 6.0)
    max_tilt: float = math.radians(22.0)
    max_thrust: float = 30.0


def _vee(m):
    return np.array([m[2, 1], m[0, 2], m[1, 0]])


@dataclass
class VelocityAttitudeController:
    """Compute total thrust and body torque for a world-frame velocity set-point."""

    gains: Gains = field(default_factory=Gains)
    integral: np.ndarray = field(default_factory=lambda: np.zeros(3))

    def reset(self):
        """Forget the integral terms, for example while standing on the ground."""
        self.integral[:] = 0.0

    def update(self, rotation, velocity, body_rates, velocity_sp, yaw_sp, yaw_rate_sp, dt):
        """Return (thrust [N], torque [Nm] in body axes)."""
        g = self.gains
        error = np.asarray(velocity_sp) - np.asarray(velocity)

        self.integral += error * np.array([g.velocity_i, g.velocity_i, g.climb_i]) * dt
        self.integral[:2] = clamp_norm(self.integral[:2], 1.5)
        self.integral[2] = np.clip(self.integral[2], -2.0, 2.0)

        accel = error * np.array([g.velocity_p, g.velocity_p, g.climb_p]) + self.integral
        accel[2] = np.clip(accel[2], -4.0, 5.0)
        # Limit the tilt by limiting the sideways part of the thrust vector.
        lift = accel[2] + GRAVITY
        accel[:2] = clamp_norm(accel[:2], lift * math.tan(g.max_tilt))

        force = g.mass * np.array([accel[0], accel[1], lift])
        thrust = float(np.clip(force @ rotation[:, 2], 0.0, g.max_thrust))

        # Wanted attitude: z axis along the force, x axis as close as possible to the heading.
        z_axis = force / np.linalg.norm(force)
        heading = np.array([math.cos(yaw_sp), math.sin(yaw_sp), 0.0])
        y_axis = np.cross(z_axis, heading)
        y_axis /= np.linalg.norm(y_axis)
        wanted = np.column_stack((np.cross(y_axis, z_axis), y_axis, z_axis))

        attitude_error = 0.5 * _vee(wanted.T @ rotation - rotation.T @ wanted)
        rate_error = np.asarray(body_rates) - rotation.T @ np.array([0.0, 0.0, yaw_rate_sp])
        torque = -np.array(g.inertia) * (
            np.array(g.attitude_p) * attitude_error + np.array(g.attitude_d) * rate_error)
        return thrust, torque
