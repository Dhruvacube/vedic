"""
VEDIC (IEEE SPACE 2026) Configuration — Derives from `BaseInterceptConfig`.

Holds parameters specific to the original SPACE 2026 conference VEDIC law:
  - Iterative fixed-point TTI solver (`tti_iterations`, `lead_fraction`)
  - Exponentially smoothed finite-difference target acceleration & turn-rate
    estimators (`accel_smooth_tau`, `turn_rate_smooth_tau`)
  - Escape-corridor bias (`corridor_bias`)
"""

from __future__ import annotations

from dataclasses import dataclass

from ..models.guidance_base import BaseInterceptConfig


@dataclass
class VEDICConfig(BaseInterceptConfig):
    """
    Parameter set for the original IEEE SPACE 2026 VEDIC controller.
    Inherits common airframe, altitude, sensor, and capture settings from
    `BaseInterceptConfig`.
    """

    lead_fraction: float = 0.8         # Fixed-point TTI lead multiplier
    corridor_bias: float = 0.15        # Lateral escape-corridor bias factor
    accel_smooth_tau: float = 0.3      # EMA time constant for target accel (s)
    turn_rate_smooth_tau: float = 0.4  # EMA time constant for target turn rate (s)
    tti_iterations: int = 2            # Fixed-point TTI refinement iterations
