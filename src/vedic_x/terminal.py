"""
VEDIC-X Singularity-Free LOS-Orthogonal Parallel Terminal Guidance (`src.vedic_x.terminal`).

Implements Proposition 2 & Theorem 2 of the IEEE T-AES paper:
  - Decomposes lag-compensated target velocity `v_t + tau_v * a_t` onto the plane
    orthogonal to the line of sight `P_perp(r_hat) = I - r_hat r_hat^T`.
  - Caps transverse speed at `eta * v_max` (`eta = 0.95`) so a guaranteed positive
    closing margin `sqrt(v_max^2 - ||v_perp||^2)` is always allocated along `+r_hat`.
  - Eliminates the head-on direction-reversal singularity (`r_hat^T v_t < 0`) of
    full-velocity vector blending across all 360-degree encounter aspects.

Supports both single 3-vectors `shape=(3,)` and batched arrays `shape=(N, 3)`.
"""

from __future__ import annotations

import numpy as np

from ..models.guidance_base import EPS


def _unit_vec(x: np.ndarray) -> np.ndarray:
    n = np.linalg.norm(x, axis=-1, keepdims=True)
    return x / np.maximum(n, EPS)


def los_orthogonal_terminal_velocity(
    los_unit: np.ndarray,
    target_vel: np.ndarray,
    target_accel: np.ndarray,
    v_max: float,
    tau_v: float = 0.35,
    eta: float = 0.95,
    accel_ff: bool = True,
) -> np.ndarray:
    """
    Compute the parallel-navigation terminal velocity vector `v_term` (Eqs. (22)-(26)):
        v_{t,eff}  = v_t + tau_v * a_t
        v_perp     = sat_{eta * v_max}( (I - r_hat r_hat^T) v_{t,eff} )
        v_parallel = sqrt(v_max^2 - ||v_perp||^2)
        v_term     = v_perp + v_parallel * r_hat
    """
    rh = _unit_vec(np.asarray(los_unit, dtype=float))
    vt = np.asarray(target_vel, dtype=float)
    at = np.asarray(target_accel, dtype=float)

    vt_eff = vt + (tau_v * at if accel_ff else 0.0)
    radial_proj = np.sum(vt_eff * rh, axis=-1, keepdims=True) * rh
    v_perp_raw = vt_eff - radial_proj

    vp_norm = np.linalg.norm(v_perp_raw, axis=-1, keepdims=True)
    cap_scale = np.minimum(1.0, (eta * v_max) / np.maximum(vp_norm, EPS))
    v_perp = v_perp_raw * cap_scale

    v_close = np.sqrt(np.maximum((v_max ** 2) - np.sum(v_perp * v_perp, axis=-1, keepdims=True), 0.0))
    return v_perp + v_close * rh


def blend_terminal_velocity(
    v_far: np.ndarray,
    los_unit: np.ndarray,
    target_vel: np.ndarray,
    target_accel: np.ndarray,
    tau: float | np.ndarray,
    v_max: float,
    tau_crit: float = 1.0,
    tau_v: float = 0.35,
    eta: float = 0.95,
    terminal_mode: str = "parallel",
    accel_ff: bool = True,
) -> tuple[np.ndarray, float | np.ndarray]:
    """
    Smoothly blend far-field Apollonius--Singer pursuit `v_far` with terminal
    guidance `v_term` inside `tau < tau_crit`.
    Returns `(v_cmd, gamma)`.
    """
    vf = np.asarray(v_far, dtype=float)
    scalar = vf.ndim == 1

    if terminal_mode == "none" or tau_crit <= EPS:
        gam_zero = 0.0 if scalar else np.zeros(vf.shape[0], dtype=float)
        return vf.copy(), gam_zero

    tau_arr = np.asarray(tau, dtype=float)
    gamma = np.clip((tau_crit - tau_arr) / tau_crit, 0.0, 1.0)
    gam_exp = float(gamma) if scalar else gamma[..., None]

    if terminal_mode == "heading":
        # Conference full-velocity target heading blend (for ablation comparison only)
        v_term = np.asarray(target_vel, dtype=float)
    else:
        v_term = los_orthogonal_terminal_velocity(
            los_unit=los_unit,
            target_vel=target_vel,
            target_accel=target_accel,
            v_max=v_max,
            tau_v=tau_v,
            eta=eta,
            accel_ff=accel_ff,
        )

    v_blend = (1.0 - gam_exp) * vf + gam_exp * v_term
    blend_norm = np.linalg.norm(v_blend, axis=-1, keepdims=True)
    v_cmd = np.where(blend_norm > EPS, (v_blend / np.maximum(blend_norm, EPS)) * v_max, vf)
    return v_cmd, (float(gamma) if scalar else gamma)
