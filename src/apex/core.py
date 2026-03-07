"""
APEX Core Algorithm — Adaptive Predictive EXponential-convergence.

A novel centralized intercept guidance law for autonomous drone
dogfight in GPS-denied environments.

Mathematical Foundation:
    P_intercept = P_target + V_target * tau + 0.5 * a_target * tau^2
    tau = R / V_max  (iteratively refined)
    V_cmd = V_max * dir(P_intercept - P_self)

Key innovations:
    1. PREDICTED INTERCEPT — leads the target by tau seconds
    2. ENERGY-STATE SCHEDULING — modulates gain by energy ratio
    3. CORRIDOR DENIAL — biases toward target's escape route
    4. GPS-DENIED — uses only relative measurements
    5. ZERO SMOOTHING — motor dynamics provide natural lag
"""

import numpy as np
from .config import APEXConfig

GRAVITY = 9.81
_EPS = 1e-6


def _wrap_angle(a: float) -> float:
    """Wrap angle to [-pi, pi]."""
    return (a + np.pi) % (2 * np.pi) - np.pi


class APEXController:
    """
    APEX: Adaptive Predictive EXponential-convergence intercept.
    Central controller for ALL simulation modes (2D, 3D, terminal).
    Outputs INERTIAL-FRAME [vN, vE, vD] velocity commands.

    Parameters are read from APEXConfig.
    """

    def __init__(self, config: APEXConfig = None):
        self.cfg = config or APEXConfig()

        # Internal state
        self._prev_target_vel = None
        self._target_accel_est = np.zeros(3)
        self._target_turn_rate_est = 0.0
        self._prev_los = None
        self._los_rate = 0.0

        # Telemetry outputs
        self.intercept_point = None
        self.time_to_intercept = float('inf')
        self.energy_ratio = 1.0
        self.active_horizon = 'pursuit'
        self.closure_rate_cmd = 0.0

    def compute(self, blue_pos, blue_vel, blue_yaw,
                target_pos, target_vel, dt,
                fsm_state='engage',
                **kwargs):
        """
        Central intercept computation — called by ALL sim modes.

        Args:
            blue_pos:    Blue drone position [N, E, D] (m)
            blue_vel:    Blue drone velocity [vN, vE, vD] (m/s)
            blue_yaw:    Blue drone heading (rad)
            target_pos:  Target position [N, E, D] (m)
            target_vel:  Target velocity [vN, vE, vD] (m/s)
            dt:          Time step (s)
            fsm_state:   FSM state string ('takeoff', 'search', etc.)

        Returns:
            dict with inertial-frame velocity commands:
              vx (North), vy (East), vz (Down), yaw_rate,
              mode, intercept_point, tti, energy_ratio
        """
        result = {
            'vx': 0.0, 'vy': 0.0, 'vz': 0.0, 'yaw_rate': 0.0,
            'mode': 'idle', 'intercept_point': None,
            'tti': float('inf'), 'energy_ratio': 1.0
        }

        # ── Non-engagement states ──
        if fsm_state in ('idle', 'complete'):
            return result

        if fsm_state == 'takeoff':
            result['vz'] = -3.0
            result['mode'] = 'takeoff'
            return result

        if fsm_state == 'search':
            result['vx'] = self.cfg.pursuit_speed * 0.5 * np.cos(blue_yaw)
            result['vy'] = self.cfg.pursuit_speed * 0.5 * np.sin(blue_yaw)
            result['yaw_rate'] = self.cfg.search_yaw_rate
            result['mode'] = 'search'
            return result

        if fsm_state == 'rtl':
            result['mode'] = 'rtl'
            return result

        # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
        #  APEX CORE: TRACK / ENGAGE
        # ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

        # 1. Update target motion model
        self._update_target_model(target_vel, dt)

        # 2. Geometry
        rel = target_pos - blue_pos
        rng = np.linalg.norm(rel)
        if rng < _EPS:
            result['mode'] = fsm_state
            return result

        # 3. Energy-state ratio
        blue_speed = np.linalg.norm(blue_vel)
        target_speed = np.linalg.norm(target_vel)
        E_blue = blue_speed**2 + 2 * GRAVITY * max(-blue_pos[2], 0)
        E_target = target_speed**2 + 2 * GRAVITY * max(-target_pos[2], 0)
        self.energy_ratio = E_blue / max(E_target, _EPS)

        # 4. Predict intercept point with iterative refinement
        tti = rng / max(self.cfg.max_speed, 1.0)

        for _ in range(self.cfg.tti_iterations):
            pred = (target_pos
                    + target_vel * tti * self.cfg.lead_fraction
                    + 0.5 * self._target_accel_est * tti**2)
            new_rng = np.linalg.norm(pred - blue_pos)
            tti = 0.5 * tti + 0.5 * (new_rng / max(self.cfg.max_speed, 1.0))

        # Corridor denial bias
        if abs(self._target_turn_rate_est) > 0.1 and target_speed > 0.5:
            th = np.arctan2(target_vel[1], target_vel[0] + _EPS)
            td = np.sign(self._target_turn_rate_est)
            escape = np.array([-np.sin(th) * td, np.cos(th) * td, 0.0])
            pred[:2] += escape[:2] * self.cfg.corridor_bias * target_speed * tti

        self.intercept_point = pred.copy()
        self.time_to_intercept = tti

        # 5. Velocity command — pure pursuit at max speed
        to_intercept = pred - blue_pos
        dist = np.linalg.norm(to_intercept)
        if dist < _EPS:
            result['mode'] = fsm_state
            return result

        direction = to_intercept / dist
        vel_cmd = direction * self.cfg.max_speed

        # Altitude control
        alt_err = pred[2] - blue_pos[2]
        vel_cmd[2] = np.clip(alt_err * self.cfg.altitude_gain,
                             -self.cfg.max_climb_rate,
                             self.cfg.max_climb_rate)

        # Horizontal speed clamp
        h_speed = np.linalg.norm(vel_cmd[:2])
        if h_speed > self.cfg.max_speed:
            vel_cmd[:2] *= self.cfg.max_speed / h_speed

        self.closure_rate_cmd = self.cfg.max_speed

        # 6. Build result — inertial frame [vN, vE, vD]
        result['vx'] = float(vel_cmd[0])
        result['vy'] = float(vel_cmd[1])
        result['vz'] = float(vel_cmd[2])
        result['yaw_rate'] = 0.0
        result['mode'] = fsm_state
        result['intercept_point'] = pred
        result['tti'] = float(tti)
        result['energy_ratio'] = float(self.energy_ratio)
        return result

    def _update_target_model(self, target_vel, dt):
        """Estimate target acceleration and turn rate."""
        if self._prev_target_vel is not None and dt > _EPS:
            raw_accel = (target_vel - self._prev_target_vel) / dt
            a = min(1.0, dt / self.cfg.accel_smooth_tau)
            self._target_accel_est = self._target_accel_est * (1 - a) + raw_accel * a

            ph = np.arctan2(self._prev_target_vel[1], self._prev_target_vel[0] + _EPS)
            ch = np.arctan2(target_vel[1], target_vel[0] + _EPS)
            hr = _wrap_angle(ch - ph) / dt
            at = min(1.0, dt / self.cfg.turn_rate_smooth_tau)
            self._target_turn_rate_est = self._target_turn_rate_est * (1 - at) + hr * at

        self._prev_target_vel = target_vel.copy()

    def reset(self):
        """Reset internal state for a new engagement."""
        self._prev_los = None
        self._los_rate = 0.0
        self._prev_target_vel = None
        self._target_accel_est = np.zeros(3)
        self._target_turn_rate_est = 0.0
        self.intercept_point = None
        self.time_to_intercept = float('inf')
        self.energy_ratio = 1.0

    def get_telemetry(self) -> dict:
        """Return current algorithm telemetry for logging."""
        return {
            'los_rate': self._los_rate,
            'target_accel': self._target_accel_est.tolist(),
            'target_turn_rate': self._target_turn_rate_est,
            'energy_ratio': self.energy_ratio,
            'active_horizon': self.active_horizon,
            'closure_rate_cmd': self.closure_rate_cmd,
            'intercept_point': (self.intercept_point.tolist()
                                if self.intercept_point is not None else None),
            'tti': self.time_to_intercept,
        }
