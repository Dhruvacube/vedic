"""
VEDIC-X (IEEE T-AES Extended Version) Configuration — Derives from `BaseInterceptConfig`.

Encapsulates all parameters for:
  1. Closed-form Apollonius + Singer maneuver intercept prediction (Sec. III)
  2. Singularity-free LOS-orthogonal parallel terminal guidance (Sec. IV)
  3. Latency-compensated Constant-Acceleration Kalman Filter (CA-KF, Sec. V)
  4. Modular ablation toggles for scientific benchmarking (Sec. VI-D)
"""

from __future__ import annotations

from dataclasses import dataclass

from ..models.guidance_base import BaseInterceptConfig


@dataclass
class VEDICXConfig(BaseInterceptConfig):
    """
    Parameter set for the extended IEEE T-AES `VEDICXController`.
    Inherits shared airframe, altitude, sensor, and capture settings from
    `BaseInterceptConfig`.
    """

    # ── Apollonius--Singer prediction (Theorem 1) ──
    tau_m: float = 1.0                 # Singer target maneuver correlation time (s)
    lead_fallback: float = 1.05        # Over-lead used only if exact_tti=False

    # ── LOS-orthogonal parallel terminal guidance (Proposition 2 & Theorem 2) ──
    tau_crit: float = 1.0              # Terminal transition horizon (s)
    transverse_cap_eta: float = 0.95   # Max fraction of v_max allocated to r_perp
    tau_v: float = 0.35                # Closed-loop inner velocity lag for a_t FF (s)
    energy_floor_enabled: bool = True  # Preserve tactical altitude when tau > tau_crit

    # ── Constant-Acceleration Kalman Filter & latency compensation (Sec. V) ──
    estimator_type: str = "ca"         # 'ca' (3-state CA-KF) or 'cv' (2-state CV-KF)
    q_ca: float = 25.0                 # Continuous white-jerk PSD (m^2/s^5)
    q_cv: float = 6.0                  # Continuous white-accel PSD (m^2/s^3)
    sensor_latency: float = 0.0        # Known sensor transport delay Delta_lat (s)
    sigma_0: float = 0.30              # Base sensor position noise floor (m)
    sigma_range_scale: float = 0.01    # Range-dependent noise slope (m/m)

    # ── Modular ablation switches ──
    exact_tti: bool = True             # True: Apollonius quadratic; False: 1-step FP
    accel_pred: bool = True            # True: include Singer displacement psi(tau)*a_t
    terminal_mode: str = "parallel"    # 'parallel' | 'heading' (conf.) | 'none'
    accel_ff: bool = True              # True: include tau_v * a_t lag feedforward
    latency_comp: bool = True          # True: forward-propagate across sensor_latency
