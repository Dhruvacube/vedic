"""
VEDIC Core Controller (IEEE SPACE 2026 Conference Formulation).

Derives from `BaseInterceptController` and uses `ExponentialMotionEstimator`.

Summary of SPACE 2026 VEDIC law:
  1. Exponential finite-difference target acceleration & turn-rate estimator
  2. Iterative fixed-point TTI update:
         pred = p_t + v_t * tau * lead_fraction + 0.5 * a_est * tau^2
         tau  <- 0.5 * tau + 0.5 * ||pred - p_b|| / v_max
  3. Escape-corridor bias normal to target heading when |turn_rate| > 0.1 rad/s
  4. Pure maximum-speed pursuit command toward predicted intercept point with
     altitude-floor protection.
"""

from __future__ import annotations

import numpy as np

from ..models.guidance_base import EPS, BaseInterceptController
from .config import VEDICConfig
from .estimator import ExponentialMotionEstimator


class VEDICController(BaseInterceptController):
    """
    Original IEEE SPACE 2026 VEDIC guidance controller.
    Shares the common `BaseInterceptController` contract with `VEDICXController`.
    """

    ALGORITHM_NAME = "vedic"

    def __init__(self, config: VEDICConfig | None = None):
        cfg = config or VEDICConfig()
        super().__init__(cfg)
        self.cfg: VEDICConfig = cfg
        self.estimator = ExponentialMotionEstimator(
            accel_tau=cfg.accel_smooth_tau,
            turn_rate_tau=cfg.turn_rate_smooth_tau,
        )
        self._los_rate = 0.0

    def _compute_engagement(
        self,
        blue_pos: np.ndarray,
        blue_vel: np.ndarray,
        blue_yaw: float,
        target_pos: np.ndarray | None,
        target_vel: np.ndarray | None,
        dt: float,
        fsm_state: str,
        target_detected: bool,
        sigma_pos: float | None,
        base_result: dict,
        **kwargs,
    ) -> dict:
        # 1. Update exponential target motion estimator
        self.estimator.step(
            pos_meas=target_pos,
            valid=target_detected and (target_pos is not None),
            dt=dt,
            vel_meas=target_vel,
        )
        est_pos, est_vel, est_accel = self.estimator.state(horizon=0.0)
        turn_rate_est = self.estimator.turn_rate

        if target_pos is None and not self.estimator._initialized:
            base_result["mode"] = fsm_state
            return base_result

        # 2. Relative geometry
        rel = est_pos - blue_pos
        rng = float(np.linalg.norm(rel))
        if rng < EPS:
            base_result["mode"] = fsm_state
            return base_result

        # 3. Specific energy ratio
        self._update_energy_ratio(blue_pos, blue_vel, est_pos, est_vel)
        target_speed = float(np.linalg.norm(est_vel))

        # 4. Fixed-point TTI iteration
        vmax = max(self.cfg.max_speed, 1.0)
        tti = rng / vmax
        pred = est_pos.copy()
        for _ in range(self.cfg.tti_iterations):
            pred = (
                est_pos
                + est_vel * (tti * self.cfg.lead_fraction)
                + 0.5 * est_accel * (tti ** 2)
            )
            new_rng = float(np.linalg.norm(pred - blue_pos))
            tti = 0.5 * tti + 0.5 * (new_rng / vmax)

        # 5. Escape-corridor bias
        if abs(turn_rate_est) > 0.1 and target_speed > 0.5:
            th = float(np.arctan2(est_vel[1], est_vel[0] + EPS))
            td = float(np.sign(turn_rate_est))
            escape_xy = np.array([-np.sin(th) * td, np.cos(th) * td], dtype=float)
            pred[:2] += escape_xy * self.cfg.corridor_bias * target_speed * tti

        self.intercept_point = pred.copy()
        self.time_to_intercept = float(tti)

        # 6. Inertial velocity command toward predicted intercept point
        to_intercept = pred - blue_pos
        dist = float(np.linalg.norm(to_intercept))
        if dist < EPS:
            base_result["mode"] = fsm_state
            return base_result

        vel_cmd = (to_intercept / dist) * self.cfg.max_speed

        # Altitude control with safety floor
        desired_alt_d = min(float(pred[2]), -self.cfg.min_altitude)
        vel_cmd[2] = self._altitude_command(blue_pos, desired_alt_d)

        # Horizontal speed clamp
        h_speed = float(np.linalg.norm(vel_cmd[:2]))
        if h_speed > self.cfg.max_speed:
            vel_cmd[:2] *= self.cfg.max_speed / h_speed

        self.closure_rate_cmd = self.cfg.max_speed

        base_result.update(
            vx=float(vel_cmd[0]),
            vy=float(vel_cmd[1]),
            vz=float(vel_cmd[2]),
            yaw_rate=0.0,
            mode=fsm_state,
            intercept_point=pred,
            tti=float(tti),
            energy_ratio=float(self.energy_ratio),
        )
        return base_result

    def reset_algorithm_state(self) -> None:
        self._los_rate = 0.0
        self.estimator.reset()

    def get_telemetry(self) -> dict:
        _, _, est_accel = self.estimator.state()
        data = super().get_telemetry()
        data.update(
            los_rate=float(self._los_rate),
            target_accel=est_accel.tolist(),
            target_turn_rate=float(self.estimator.turn_rate),
        )
        return data
