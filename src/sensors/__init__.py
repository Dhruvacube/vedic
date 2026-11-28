"""
Shared Omnidirectional Relative Target Sensor (`src.sensors`).

Implements `BaseSensor` for GPS-denied 360-degree radar / 3-D LiDAR / fused
vision target localization. Supports both:
  - Immediate mode (`latency=0.0`, used in SPACE 2026 VEDIC baseline)
  - Transport-delayed, range-proportional noise + packet-dropout mode
    (`latency > 0`, `sigma_range_scale > 0`, used in T-AES VEDIC-X)
"""

from __future__ import annotations

from collections import deque
import numpy as np

from ..models.guidance_base import BaseInterceptConfig, BaseSensor


class OmniSensor(BaseSensor):
    """
    360-degree omnidirectional relative sensor for GNSS-denied pursuit.
    """

    def __init__(
        self,
        config: BaseInterceptConfig | None = None,
        latency: float = 0.0,
        dropout_prob: float | None = None,
        sigma_0: float | None = None,
        sigma_range_scale: float = 0.0,
        rng: np.random.Generator | None = None,
    ):
        self.max_range = float(getattr(config, "sensor_range", 200.0)) if config else 200.0
        self.pos_noise = float(getattr(config, "sensor_noise_pos", 2.0)) if config else 2.0
        self.vel_noise = float(getattr(config, "sensor_noise_vel", 1.0)) if config else 1.0

        # Optional T-AES range-linear noise model: sigma(R) = sigma_0 + sigma_1 * R
        self.sigma_0 = sigma_0
        self.sigma_range_scale = float(sigma_range_scale)
        self.latency = max(0.0, float(latency))
        self.dropout_prob = dropout_prob  # If None, uses range-dependent p_close..p_far

        self.p_close = 0.99
        self.p_far = 0.70
        self._rng = rng or np.random.default_rng()

        self._prev_pos_est: np.ndarray | None = None
        self._vel_estimate = np.zeros(3, dtype=float)
        self._history: deque[tuple[float, np.ndarray, np.ndarray]] = deque()
        self._clock = 0.0

    def detect(
        self,
        blue_pos: np.ndarray,
        blue_vel: np.ndarray,
        target_pos: np.ndarray,
        target_vel: np.ndarray,
        dt: float,
    ) -> dict:
        blue_pos = np.asarray(blue_pos, dtype=float)
        target_pos = np.asarray(target_pos, dtype=float)
        target_vel = np.asarray(target_vel, dtype=float)
        self._clock += max(0.0, float(dt))

        # Maintain delayed target trajectory buffer when latency > 0
        if self.latency > 1e-6:
            self._history.append((self._clock, target_pos.copy(), target_vel.copy()))
            query_t = self._clock - self.latency
            while len(self._history) > 1 and self._history[1][0] <= query_t:
                self._history.popleft()
            _, delayed_pos, delayed_vel = self._history[0]
        else:
            delayed_pos, delayed_vel = target_pos, target_vel

        rel = delayed_pos - blue_pos
        rng = float(np.linalg.norm(rel))

        frac = min(1.0, rng / max(self.max_range, 1e-6))
        if self.sigma_0 is not None:
            sigma_pos = float(self.sigma_0 + self.sigma_range_scale * rng)
        else:
            sigma_pos = float(self.pos_noise * (0.5 + 0.5 * frac))

        result = {
            "detected": False,
            "target_pos": None,
            "target_vel": None,
            "range": rng,
            "confidence": 0.0,
            "sigma_pos": sigma_pos,
        }

        if rng > self.max_range or rng < 0.05:
            self._prev_pos_est = None
            return result

        if self.dropout_prob is not None:
            p_det = 1.0 - float(self.dropout_prob)
        else:
            p_det = self.p_close * (1.0 - frac) + self.p_far * frac

        if self._rng.random() > p_det:
            return result

        noise_pos = self._rng.standard_normal(3) * sigma_pos
        est_pos = delayed_pos + noise_pos

        if self._prev_pos_est is not None and dt > 1e-6:
            diff_vel = (est_pos - self._prev_pos_est) / dt
            noise_vel = self._rng.standard_normal(3) * self.vel_noise * (0.5 + 0.5 * frac)
            est_vel = 0.5 * diff_vel + 0.5 * (delayed_vel + noise_vel)
            alpha = min(1.0, dt / 0.3)
            self._vel_estimate = self._vel_estimate * (1.0 - alpha) + est_vel * alpha
        else:
            noise_vel = self._rng.standard_normal(3) * self.vel_noise
            self._vel_estimate = delayed_vel + noise_vel

        self._prev_pos_est = est_pos.copy()
        result["detected"] = True
        result["target_pos"] = est_pos
        result["target_vel"] = self._vel_estimate.copy()
        result["confidence"] = float(1.0 - 0.5 * frac)
        return result

    def reset(self) -> None:
        self._prev_pos_est = None
        self._vel_estimate = np.zeros(3, dtype=float)
        self._history.clear()
        self._clock = 0.0


__all__ = ["OmniSensor"]
