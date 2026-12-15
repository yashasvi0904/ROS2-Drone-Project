"""Constant-velocity Kalman filter for the position of the vehicle on the ground."""

import numpy as np

from drone_autonomy.geometry import clamp_norm


class TargetFilter:
    """
    Smooths the measured vehicle position, estimates its velocity and bridges short gaps.

    A new target only counts as confirmed after a few detections that agree with each other.

    State: [x, y, vx, vy] in the world frame.
    """

    def __init__(self, accel_noise=1.0, measurement_noise=0.08, gate=1.5, max_gate=2.5,
                 confirmations=4, max_speed=3.0):
        self.accel_noise = accel_noise              # how hard the car may accelerate [m/s^2]
        self.measurement_noise = measurement_noise  # position error of one detection [m]
        self.gate = gate                            # reject detections further away than this [m]
        self.max_gate = max_gate                    # ... and never open the gate further
        self.confirmations = confirmations
        self.max_speed = max_speed                  # a ground vehicle is not faster [m/s]
        self.reset()

    def reset(self):
        """Forget the target."""
        self.state = None
        self.covariance = None
        self.time = None                # time the state is valid for
        self.last_measurement = None    # time of the last accepted detection
        self.count = 0                  # accepted detections of this target

    @property
    def initialized(self):
        """True once there is a target."""
        return self.state is not None

    @property
    def confirmed(self):
        """True once the target has been seen often enough to trust it."""
        return self.count >= self.confirmations

    def _propagate(self, dt):
        transition = np.eye(4)
        transition[0, 2] = transition[1, 3] = dt
        gain = np.array([[0.5 * dt * dt, 0.0], [0.0, 0.5 * dt * dt], [dt, 0.0], [0.0, dt]])
        noise = gain @ gain.T * self.accel_noise ** 2
        return (transition @ self.state,
                transition @ self.covariance @ transition.T + noise)

    def predict(self, now):
        """Return (position, velocity) extrapolated to `now`, without changing the filter."""
        dt = max(0.0, now - self.time)
        return self.state[:2] + dt * self.state[2:], self.state[2:].copy()

    def update(self, measurement, now, noise=None):
        """Use a measured (x, y). Returns False when it was rejected as an outlier."""
        noise = self.measurement_noise if noise is None else noise
        measurement = np.asarray(measurement, dtype=float)
        if not self.initialized:
            self.state = np.array([measurement[0], measurement[1], 0.0, 0.0])
            self.covariance = np.diag([0.1, 0.1, 4.0, 4.0])
            self.time = self.last_measurement = now
            self.count = 1
            return True

        dt = now - self.time
        if dt < 0.0:
            return False
        state, covariance = self._propagate(dt)
        innovation = measurement - state[:2]
        # The gate opens while the target is hidden, because the prediction gets less certain.
        spread = 3.0 * np.sqrt(max(covariance[0, 0], covariance[1, 1]))
        if np.linalg.norm(innovation) > np.clip(spread, self.gate, self.max_gate):
            return False

        observe = np.eye(2, 4)
        s = observe @ covariance @ observe.T + np.eye(2) * noise ** 2
        gain = covariance @ observe.T @ np.linalg.inv(s)
        self.state = state + gain @ innovation
        self.state[2:] = clamp_norm(self.state[2:], self.max_speed)
        self.covariance = (np.eye(4) - gain @ observe) @ covariance
        self.count += 1
        self.time = self.last_measurement = now
        return True
