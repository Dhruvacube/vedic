"""
VEDIC (IEEE SPACE 2026) Target Motion Estimator.

Implements `BaseStateEstimator` using exponentially smoothed finite-difference
target velocity, acceleration, and horizontal turn-rate estimation, matching
the original SPACE 2026 conference formulation.
"""

from __future__ import annotations

import numpy as np

from ..models.guidance_base import EPS, BaseStateEstimator
from ..utils import wrap_angle


class ExponentialMotionEstimator(BaseStateEstimator):
    """
    First-order exponentially smoothed finite-difference estimator for target
    position, velocity, acceleration, and turn rate (SPACE 2026 baseline).
    """

    def __init__(self, accel_tau: float = 0.3, turn_rate_tau: float = 0.4):
        self.accel_tau = float(accel_tau)
        self.turn_rate_tau = float(turn_rate_tau)
        self._pos = np.zeros(3, dtype=float)
        self._vel = np.zeros(3, dtype=float)
        self._accel = np.zeros(3, dtype=float)
        self._turn_rate = 0.0
        self._prev_vel: np.ndarray | None = None
        self._initialized = False

    @property
    def turn_rate(self) -> float:
        return float(self._turn_rate)

    def step(
        self,
        pos_meas: np.ndarray | None,
        valid: bool,
        dt: float,
        sigma_pos: float = 1.0,
        vel_meas: np.ndarray | None = None,
    ) -> None:
        if not valid or pos_meas is None:
            if self._initialized and dt > EPS:
                self._pos = self._pos + self._vel * dt
            return

        pos_arr = np.asarray(pos_meas, dtype=float)
        if vel_meas is not None:
            vel_arr = np.asarray(vel_meas, dtype=float)
        elif self._initialized and dt > EPS:
            vel_arr = (pos_arr - self._pos) / dt
        else:
            vel_arr = np.zeros(3, dtype=float)

        if self._prev_vel is not None and dt > EPS:
            raw_accel = (vel_arr - self._prev_vel) / dt
            a_alpha = min(1.0, dt / max(self.accel_tau, EPS))
            self._accel = self._accel * (1.0 - a_alpha) + raw_accel * a_alpha

            prev_heading = float(np.arctan2(self._prev_vel[1], self._prev_vel[0] + EPS))
            curr_heading = float(np.arctan2(vel_arr[1], vel_arr[0] + EPS))
            heading_rate = wrap_angle(curr_heading - prev_heading) / dt
            w_alpha = min(1.0, dt / max(self.turn_rate_tau, EPS))
            self._turn_rate = self._turn_rate * (1.0 - w_alpha) + heading_rate * w_alpha

        self._pos = pos_arr.copy()
        self._vel = vel_arr.copy()
        self._prev_vel = vel_arr.copy()
        self._initialized = True

    def state(self, horizon: float = 0.0) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        if horizon > 0.0:
            p = self._pos + self._vel * horizon
        else:
            p = self._pos.copy()
        return p, self._vel.copy(), self._accel.copy()

    def reset(self) -> None:
        self._pos = np.zeros(3, dtype=float)
        self._vel = np.zeros(3, dtype=float)
        self._accel = np.zeros(3, dtype=float)
        self._turn_rate = 0.0
        self._prev_vel = None
        self._initialized = False
