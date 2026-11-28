"""
VEDIC-X Target State Estimators (`src.vedic_x.estimator`).

Implements `BaseStateEstimator` via decoupled scalar-innovation Kalman filters
sharing a single per-axis covariance matrix (zero matrix inversions, < 60 FLOPs):
  - `ConstantAccelKalmanEstimator` (CA-KF, 3 states/axis: pos, vel, accel)
  - `ConstantVelKalmanEstimator`   (CV-KF, 2 states/axis: pos, vel)

Includes exact open-loop forward state propagation across sensor transport
latency `horizon = Delta_lat` (Section V of IEEE T-AES paper).
"""

from __future__ import annotations

import numpy as np

from ..models.guidance_base import EPS, BaseStateEstimator


class _DecoupledAxisKalmanBase(BaseStateEstimator):
    """
    Shared rank-1 scalar-innovation Kalman filter across 3 Cartesian NED axes.
    State matrix `X` has shape `(3, order)` -> rows [N, E, D], cols [pos, vel(, accel)].
    """

    def __init__(self, order: int, process_psd: float, default_dt: float = 0.05):
        assert order in (2, 3)
        self.order = order
        self.q = float(process_psd)
        self.default_dt = float(default_dt)
        self.X = np.zeros((3, order), dtype=float)
        self.P = np.zeros((order, order), dtype=float)
        self._initialized = False

    def _build_fq(self, dt: float) -> tuple[np.ndarray, np.ndarray]:
        if self.order == 2:
            f_mat = np.array([[1.0, dt], [0.0, 1.0]], dtype=float)
            q_mat = self.q * np.array(
                [[(dt ** 3) / 3.0, (dt ** 2) / 2.0], [(dt ** 2) / 2.0, dt]],
                dtype=float,
            )
        else:
            f_mat = np.array(
                [[1.0, dt, 0.5 * dt * dt], [0.0, 1.0, dt], [0.0, 0.0, 1.0]],
                dtype=float,
            )
            q_mat = self.q * np.array(
                [
                    [(dt ** 5) / 20.0, (dt ** 4) / 8.0, (dt ** 3) / 6.0],
                    [(dt ** 4) / 8.0, (dt ** 3) / 3.0, (dt ** 2) / 2.0],
                    [(dt ** 3) / 6.0, (dt ** 2) / 2.0, dt],
                ],
                dtype=float,
            )
        return f_mat, q_mat

    @property
    def initialized(self) -> bool:
        return self._initialized

    def step(
        self,
        pos_meas: np.ndarray | None,
        valid: bool,
        dt: float,
        sigma_pos: float = 1.0,
        vel_meas: np.ndarray | None = None,
    ) -> None:
        dt_eff = float(dt) if dt > EPS else self.default_dt
        sigma = max(float(sigma_pos), 1e-3)

        if self._initialized:
            f_mat, q_mat = self._build_fq(dt_eff)
            self.X = self.X @ f_mat.T
            self.P = f_mat @ self.P @ f_mat.T + q_mat

        if not valid or pos_meas is None:
            return

        z = np.asarray(pos_meas, dtype=float)
        if not self._initialized:
            self.X.fill(0.0)
            self.X[:, 0] = z
            if vel_meas is not None:
                self.X[:, 1] = np.asarray(vel_meas, dtype=float)
            diag = [sigma ** 2, 10.0 ** 2] + ([5.0 ** 2] if self.order == 3 else [])
            self.P = np.diag(diag)
            self._initialized = True
            return

        # Rank-1 scalar innovation update across all 3 axes simultaneously (Eq. (34))
        s_innov = self.P[0, 0] + sigma ** 2
        k_gain = self.P[:, 0] / max(s_innov, EPS)  # shape (order,)
        innov = z - self.X[:, 0]                   # shape (3,)
        self.X = self.X + np.outer(innov, k_gain)
        self.P = self.P - np.outer(k_gain, self.P[0, :])
        self.P = 0.5 * (self.P + self.P.T)         # preserve symmetry

    def state(self, horizon: float = 0.0) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        p = self.X[:, 0].copy()
        v = self.X[:, 1].copy()
        a = self.X[:, 2].copy() if self.order == 3 else np.zeros(3, dtype=float)
        if horizon > 0.0:
            h = float(horizon)
            p = p + v * h + 0.5 * a * (h ** 2)
            v = v + a * h
        return p, v, a

    def reset(self) -> None:
        self.X.fill(0.0)
        self.P.fill(0.0)
        self._initialized = False


class ConstantAccelKalmanEstimator(_DecoupledAxisKalmanBase):
    """3-state-per-axis Constant-Acceleration Kalman Filter (CA-KF) for VEDIC-X."""

    def __init__(self, q_ca: float = 25.0, default_dt: float = 0.05):
        super().__init__(order=3, process_psd=q_ca, default_dt=default_dt)


class ConstantVelKalmanEstimator(_DecoupledAxisKalmanBase):
    """2-state-per-axis Constant-Velocity Kalman Filter (CV-KF) for ablations/baselines."""

    def __init__(self, q_cv: float = 6.0, default_dt: float = 0.05):
        super().__init__(order=2, process_psd=q_cv, default_dt=default_dt)
