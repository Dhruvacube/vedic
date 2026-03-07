"""
Omnidirectional Sensor — GPS-Denied Target Detection.

360-degree radar/lidar sensor for GPS-denied engagement.
Unlike a forward-facing camera, detects target from any direction.
"""

import numpy as np
from .config import VEDICConfig


class OmniSensor:
    """
    360-degree radar/lidar sensor for GPS-denied engagement.

    Provides noisy position and velocity estimates without
    heading dependency (unlike body-mounted camera).
    """

    def __init__(self, config: VEDICConfig = None):
        cfg = config or VEDICConfig()
        self.max_range = cfg.sensor_range
        self.pos_noise = cfg.sensor_noise_pos
        self.vel_noise = cfg.sensor_noise_vel
        self.p_close = 0.99
        self.p_far = 0.70

        self._prev_pos_est = None
        self._vel_estimate = np.zeros(3)

    def detect(self, blue_pos, blue_vel, target_pos, target_vel, dt):
        """
        Attempt target detection.

        Returns dict: detected, target_pos, target_vel, range, confidence
        """
        rel = target_pos - blue_pos
        rng = np.linalg.norm(rel)

        result = {
            'detected': False, 'target_pos': None,
            'target_vel': None, 'range': rng, 'confidence': 0.0,
        }

        if rng > self.max_range or rng < 0.1:
            self._prev_pos_est = None
            return result

        frac = rng / self.max_range
        p_det = self.p_close * (1 - frac) + self.p_far * frac
        if np.random.random() > p_det:
            return result

        noise_pos = np.random.randn(3) * self.pos_noise * (0.5 + 0.5 * frac)
        est_pos = target_pos + noise_pos

        if self._prev_pos_est is not None and dt > 1e-6:
            diff_vel = (est_pos - self._prev_pos_est) / dt
            noise_vel = np.random.randn(3) * self.vel_noise * (0.5 + 0.5 * frac)
            est_vel = 0.5 * diff_vel + 0.5 * (target_vel + noise_vel)
            alpha = min(1.0, dt / 0.3)
            self._vel_estimate = self._vel_estimate * (1 - alpha) + est_vel * alpha
        else:
            noise_vel = np.random.randn(3) * self.vel_noise
            self._vel_estimate = target_vel + noise_vel

        self._prev_pos_est = est_pos.copy()
        result['detected'] = True
        result['target_pos'] = est_pos
        result['target_vel'] = self._vel_estimate.copy()
        result['confidence'] = 1.0 - 0.5 * frac
        return result

    def reset(self):
        self._prev_pos_est = None
        self._vel_estimate = np.zeros(3)
