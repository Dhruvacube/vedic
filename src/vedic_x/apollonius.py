"""
VEDIC-X Apollonius--Singer Intercept Predictor (`src.vedic_x.apollonius`).

Implements Proposition 1 & Theorem 1 of the IEEE T-AES paper:
  - `tti_apollonius`       : Exact closed-form positive root of
                             (v_max^2 - ||v_t||^2) tau^2 - 2(r^T v_t) tau - ||r||^2 = 0
  - `tti_fixed_point`      : Fixed-point TTI map (for baseline/ablation comparison)
  - `singer_displacement`  : Bounded Gauss-Markov maneuver displacement
                             psi_{tau_m}(tau) * a_t = tau_m^2 (e^{-tau/tau_m} - 1 + tau/tau_m) a_t
  - `predict_intercept_point`: Complete Apollonius--Singer 1-step refined aim point (p*, tau).

All functions accept both single 3-vectors `shape=(3,)` and batched arrays `shape=(N, 3)`.
"""

from __future__ import annotations

import numpy as np

from ..models.guidance_base import EPS


def tti_apollonius(
    rel_pos: np.ndarray,
    target_vel: np.ndarray,
    v_max: float,
    lead: float = 1.0,
) -> float | np.ndarray:
    """
    Closed-form constant-velocity Apollonius time-to-intercept (Theorem 1).
    Falls back smoothly to ||r|| / v_max if noisy ||lead * v_t|| >= v_max.
    """
    r = np.asarray(rel_pos, dtype=float)
    vt = np.asarray(target_vel, dtype=float)
    scalar = r.ndim == 1

    a = (v_max ** 2) - (lead ** 2) * np.sum(vt * vt, axis=-1)
    b = -2.0 * lead * np.sum(r * vt, axis=-1)
    c = -np.sum(r * r, axis=-1)

    disc = b * b - 4.0 * a * c
    ok = (a > EPS) & (disc >= 0.0)
    safe_a = np.where(ok, a, 1.0)
    sq = np.sqrt(np.maximum(disc, 0.0))
    tau = np.where(ok, (-b + sq) / (2.0 * safe_a), np.nan)

    fallback = np.linalg.norm(r, axis=-1) / max(v_max, EPS)
    tau = np.where(np.isfinite(tau) & (tau > 0.0), tau, fallback)
    return float(tau) if scalar else tau


def tti_fixed_point(
    rel_pos: np.ndarray,
    target_vel: np.ndarray,
    v_max: float,
    lead: float = 1.05,
    iters: int = 1,
) -> float | np.ndarray:
    """Fixed-point TTI iteration analyzed in Proposition 1."""
    r = np.asarray(rel_pos, dtype=float)
    vt = np.asarray(target_vel, dtype=float)
    scalar = r.ndim == 1
    vmax_safe = max(v_max, EPS)

    tau = np.linalg.norm(r, axis=-1) / vmax_safe
    for _ in range(iters):
        tau_exp = tau if scalar else tau[..., None]
        tau = np.linalg.norm(r + lead * vt * tau_exp, axis=-1) / vmax_safe
    return float(tau) if scalar else tau


def singer_displacement(
    target_accel: np.ndarray,
    tau: float | np.ndarray,
    tau_m: float = 1.0,
) -> np.ndarray:
    """
    Expected target maneuver displacement under a zero-mean Singer process:
        psi_{tau_m}(tau) = tau_m^2 * (exp(-tau / tau_m) - 1 + tau / tau_m)
    Behaves as 0.5 * a_t * tau^2 for tau << tau_m, and O(tau_m * tau) as tau -> inf.
    """
    a = np.asarray(target_accel, dtype=float)
    tm = max(float(tau_m), EPS)
    tau_arr = np.asarray(tau, dtype=float)
    x = tau_arr / tm
    psi = (tm ** 2) * (np.exp(-x) - 1.0 + x)
    if a.ndim == 1:
        return a * float(psi)
    return a * psi[..., None]


def predict_intercept_point(
    blue_pos: np.ndarray,
    target_pos: np.ndarray,
    target_vel: np.ndarray,
    target_accel: np.ndarray,
    v_max: float,
    tau_m: float = 1.0,
    exact_tti: bool = True,
    accel_pred: bool = True,
    lead_fallback: float = 1.05,
) -> tuple[np.ndarray, float | np.ndarray]:
    """
    Compute the Apollonius--Singer predicted intercept point `p_star` and refined
    time-to-intercept `tau` (Eq. (18) / Algorithm 1 Step 2 of IEEE T-AES paper).
    """
    pb = np.asarray(blue_pos, dtype=float)
    pt = np.asarray(target_pos, dtype=float)
    vt = np.asarray(target_vel, dtype=float)
    at = np.asarray(target_accel, dtype=float)
    scalar = pb.ndim == 1

    r = pt - pb
    if exact_tti:
        tau = tti_apollonius(r, vt, v_max, lead=1.0)
        lead = 1.0
    else:
        tau = tti_fixed_point(r, vt, v_max, lead=lead_fallback, iters=1)
        lead = lead_fallback

    tau_exp = tau if scalar else tau[..., None]
    p_star = pt + lead * vt * tau_exp

    if accel_pred:
        p_star = p_star + singer_displacement(at, tau, tau_m)
        tau_ref = np.linalg.norm(p_star - pb, axis=-1) / max(v_max, EPS)
        tau = float(tau_ref) if scalar else tau_ref
        tau_exp = tau if scalar else tau[..., None]
        p_star = pt + lead * vt * tau_exp + singer_displacement(at, tau, tau_m)

    return p_star, tau
