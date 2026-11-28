"""
VEDIC-X Core Controller (`src.vedic_x.core` — IEEE T-AES Extended Architecture).

Derives from the exact same `BaseInterceptController` base class as
`VEDICController` (`src.vedic`), composing three modular building blocks:
  1. `estimator.py`  : Latency-compensated Constant-Acceleration Kalman Filter (CA-KF)
  2. `apollonius.py` : Exact quadratic Apollonius TTI + Singer maneuver displacement
  3. `terminal.py`   : Singularity-free LOS-orthogonal parallel terminal guidance
"""

from __future__ import annotations

import numpy as np

from ..models.guidance_base import EPS, BaseInterceptController
from .apollonius import predict_intercept_point
from .config import VEDICXConfig
from .estimator import ConstantAccelKalmanEstimator, ConstantVelKalmanEstimator
from .terminal import blend_terminal_velocity


class VEDICXController(BaseInterceptController):
    """
    Extended VEDIC-X guidance and estimation controller (IEEE T-AES).

    Drop-in compatible with `VEDICController.compute(...)` across `DogfightSimulation`,
    `VisualDogfightSimulation`, and `VisualDogfightSimulation3D`.
    """

    ALGORITHM_NAME = "vedic_x"

    def __init__(self, config: VEDICXConfig | None = None):
        cfg = config or VEDICXConfig()
        super().__init__(cfg)
        self.cfg: VEDICXConfig = cfg

        if cfg.estimator_type == "cv" or not cfg.accel_pred:
            self.estimator = ConstantVelKalmanEstimator(q_cv=cfg.q_cv)
        else:
            self.estimator = ConstantAccelKalmanEstimator(q_ca=cfg.q_ca)

        self.terminal_blend_gamma: float = 0.0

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
        # 1. Determine measurement noise std dev sigma(R)
        if sigma_pos is None:
            if target_pos is not None:
                rng_meas = float(np.linalg.norm(target_pos - blue_pos))
            else:
                rng_meas = 50.0
            sigma_eff = self.cfg.sigma_0 + self.cfg.sigma_range_scale * rng_meas
        else:
            sigma_eff = float(sigma_pos)

        # 2. CA-KF / CV-KF update (or dropout coast) + transport-delay propagation
        self.estimator.step(
            pos_meas=target_pos,
            valid=target_detected and (target_pos is not None),
            dt=dt,
            sigma_pos=sigma_eff,
            vel_meas=target_vel,
        )
        if not self.estimator.initialized:
            base_result["mode"] = fsm_state
            return base_result

        horizon = self.cfg.sensor_latency if self.cfg.latency_comp else 0.0
        est_pos, est_vel, est_accel = self.estimator.state(horizon=horizon)

        rel = est_pos - blue_pos
        rng = float(np.linalg.norm(rel))
        if rng < EPS:
            base_result["mode"] = fsm_state
            return base_result
        los_unit = rel / rng

        # 3. Telemetry: specific mechanical energy ratio
        self._update_energy_ratio(blue_pos, blue_vel, est_pos, est_vel)

        # 4. Apollonius--Singer intercept prediction (Theorem 1)
        p_star, tau = predict_intercept_point(
            blue_pos=blue_pos,
            target_pos=est_pos,
            target_vel=est_vel,
            target_accel=est_accel,
            v_max=self.cfg.max_speed,
            tau_m=self.cfg.tau_m,
            exact_tti=self.cfg.exact_tti,
            accel_pred=self.cfg.accel_pred,
            lead_fallback=self.cfg.lead_fallback,
        )
        self.intercept_point = p_star.copy()
        self.time_to_intercept = float(tau)

        to_star = p_star - blue_pos
        dist_star = float(np.linalg.norm(to_star))
        if dist_star < EPS:
            base_result["mode"] = fsm_state
            return base_result
        v_far = (to_star / dist_star) * self.cfg.max_speed

        # 5. Singularity-free LOS-orthogonal terminal guidance (Prop. 2 & Thm. 2)
        vel_cmd, gamma = blend_terminal_velocity(
            v_far=v_far,
            los_unit=los_unit,
            target_vel=est_vel,
            target_accel=est_accel,
            tau=float(tau),
            v_max=self.cfg.max_speed,
            tau_crit=self.cfg.tau_crit,
            tau_v=self.cfg.tau_v,
            eta=self.cfg.transverse_cap_eta,
            terminal_mode=self.cfg.terminal_mode,
            accel_ff=self.cfg.accel_ff,
        )
        self.terminal_blend_gamma = float(gamma)
        self.active_horizon = "terminal_parallel" if gamma > 0.0 else "apollonius_singer"

        # 6. Pre-terminal kinetic/potential energy reserve & hard safety floor
        target_speed = float(np.linalg.norm(est_vel))
        if (
            self.cfg.energy_floor_enabled
            and (target_speed / max(self.cfg.max_speed, EPS) > 0.85)
            and (blue_pos[2] > -self.cfg.tactical_altitude)
            and (tau > self.cfg.tau_crit)
        ):
            vel_cmd[2] = min(0.0, float(vel_cmd[2]))

        # Hard minimum AGL altitude safety protection
        min_alt_d = -self.cfg.min_altitude
        if blue_pos[2] > min_alt_d:
            vel_cmd[2] = -self.cfg.max_climb_rate
        else:
            vel_cmd[2] = float(
                np.clip(vel_cmd[2], -self.cfg.max_climb_rate, self.cfg.max_climb_rate)
            )

        h_speed = float(np.linalg.norm(vel_cmd[:2]))
        if h_speed > self.cfg.max_speed:
            vel_cmd[:2] *= self.cfg.max_speed / h_speed

        self.closure_rate_cmd = float(np.dot(vel_cmd - est_vel, los_unit))

        base_result.update(
            vx=float(vel_cmd[0]),
            vy=float(vel_cmd[1]),
            vz=float(vel_cmd[2]),
            yaw_rate=0.0,
            mode=fsm_state,
            intercept_point=p_star,
            tti=float(tau),
            energy_ratio=float(self.energy_ratio),
            gamma=float(gamma),
        )
        return base_result

    def reset_algorithm_state(self) -> None:
        self.terminal_blend_gamma = 0.0
        self.estimator.reset()

    def get_telemetry(self) -> dict:
        est_pos, est_vel, est_accel = self.estimator.state()
        data = super().get_telemetry()
        data.update(
            gamma=float(self.terminal_blend_gamma),
            target_pos_est=est_pos.tolist(),
            target_vel_est=est_vel.tolist(),
            target_accel_est=est_accel.tolist(),
        )
        return data
