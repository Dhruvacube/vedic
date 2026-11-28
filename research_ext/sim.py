"""
Batched Monte Carlo engagement simulator for the T-AES extension of the
SPACE 2026 VEDIC paper.

Everything is vectorised over N independent engagements, so thousands of
runs can be simulated in seconds using NumPy only.

Frame: NED (z down, altitude = -z).

Components
----------
* Target models      : straight, turn, weave, jink (Poisson bang-bang), break (reactive)
* Sensor             : position-only, range-dependent noise, latency, dropouts
* Estimators         : 'fd' (finite difference + EMA, as in the conference paper),
                       'cv' (constant-velocity Kalman), 'ca' (constant-acceleration Kalman)
* Guidance laws      : PP, PN, APN, VEDIC-C (conference), VEDIC-X (proposed) + ablations
* Interceptor plant  : velocity loop (tau_v) + attitude/acceleration lag (tau_a),
                       tilt-limited acceleration, speed limits, altitude floor
* Metrics            : capture, time-to-capture, first-pass miss distance (with
                       sub-step closest-approach interpolation), control effort
"""

from __future__ import annotations

from dataclasses import dataclass, replace
import os
import sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from src.vedic_x.apollonius import (
    singer_displacement as singer_disp,
    tti_apollonius as tti_exact,
    tti_fixed_point,
)

G = 9.81
EPS = 1e-9


# ════════════════════════════════════════════════════════════════════
#  Configuration
# ════════════════════════════════════════════════════════════════════

@dataclass
class SimConfig:
    # Integration / rates
    dt: float = 0.01                 # plant integration step (s)
    guidance_hz: float = 20.0        # sensor + guidance update rate (Hz)
    t_max: float = 40.0              # engagement time limit (s)

    # Interceptor
    v_max: float = 20.0              # max speed (m/s)
    vz_max: float = 8.0              # max vertical speed (m/s)
    a_max: float = G * np.tan(np.radians(45.0))   # tilt-limited accel (m/s^2)
    tau_v: float = 0.35              # velocity-loop time constant (s)
    tau_a: float = 0.12              # attitude / accel lag (s)
    h_min: float = 5.0               # altitude floor (m)
    h_tactical: float = 20.0         # tactical altitude (m)
    blue_alt0: float = 20.0          # initial altitude (m)

    # Target
    nu: float = 0.6                  # speed ratio |v_t| / v_max
    at_max: float = 6.0              # target lateral accel limit (m/s^2)
    r0_range: tuple = (60.0, 150.0)  # initial range (m)
    tgt_alt_range: tuple = (15.0, 50.0)

    # Sensor
    sigma0: float = 0.3              # position noise floor (m)
    sigma1: float = 0.01             # range-proportional noise (m/m)
    latency: float = 0.08            # measurement transport latency (s)
    p_drop: float = 0.05             # dropout probability per sample
    sensor_range: float = 300.0

    # Estimators
    q_cv: float = 6.0                # CV-KF white-accel PSD
    q_ca: float = 25.0               # CA-KF white-jerk PSD
    fd_tau: float = 0.3              # EMA constant of FD estimator (s)

    # Metrics
    r_capture: float = 1.0           # capture radius (m)
    r_engage: float = 15.0           # range to define a "pass"


@dataclass
class LawConfig:
    name: str = 'vedic_x'
    estimator: str = 'ca'            # 'fd' | 'cv' | 'ca'
    # PN / APN
    N: float = 4.0
    # VEDIC common
    lead: float = 1.05               # L
    tau_crit: float = 1.0            # terminal threshold (s)
    energy_floor: bool = True
    # VEDIC-X switches (for ablations)
    exact_tti: bool = True
    accel_pred: bool = True
    terminal: str = 'parallel'       # 'parallel' | 'heading' (conference) | 'none'
    accel_ff: bool = True
    tau_m: float = 1.0               # Singer maneuver time constant (s)
    latency_comp: bool = True


# ════════════════════════════════════════════════════════════════════
#  Helpers
# ════════════════════════════════════════════════════════════════════

def _norm(x):
    return np.linalg.norm(x, axis=-1)


def _unit(x):
    n = _norm(x)[..., None]
    return x / np.maximum(n, EPS)


def _sat(x, lim):
    """Saturate vector norm row-wise."""
    n = _norm(x)[..., None]
    return x * np.minimum(1.0, lim / np.maximum(n, EPS))


# ════════════════════════════════════════════════════════════════════
#  Targets
# ════════════════════════════════════════════════════════════════════

class Targets:
    MODES = ('straight', 'turn', 'weave', 'jink', 'break')

    def __init__(self, N, cfg: SimConfig, modes, rng: np.random.Generator):
        self.N = N
        self.cfg = cfg
        self.rng = rng
        self.mode = np.asarray(modes)
        self.speed = cfg.nu * cfg.v_max * np.ones(N)

        R0 = rng.uniform(*cfg.r0_range, N)
        brg = rng.uniform(0, 2 * np.pi, N)
        alt = rng.uniform(*cfg.tgt_alt_range, N)
        self.p = np.stack([R0 * np.cos(brg), R0 * np.sin(brg), -alt], axis=1)
        self.psi = rng.uniform(0, 2 * np.pi, N)     # all aspects incl. head-on
        self.vz_amp = rng.uniform(0.0, 2.0, N)
        self.vz_w = 2 * np.pi / rng.uniform(4.0, 10.0, N)
        self.vz_ph = rng.uniform(0, 2 * np.pi, N)

        self.turn_a = rng.uniform(0.3, 1.0, N) * cfg.at_max * rng.choice([-1, 1], N)
        self.weave_A = rng.uniform(0.5, 1.0, N) * cfg.at_max
        self.weave_w = 2 * np.pi / rng.uniform(2.0, 6.0, N)
        self.weave_ph = rng.uniform(0, 2 * np.pi, N)
        self.jink_sign = rng.choice([-1.0, 1.0], N)
        self.break_R = rng.uniform(15.0, 30.0, N)
        self.breaking = np.zeros(N, bool)
        self.break_sign = np.ones(N)

        self.a_lat = np.zeros(N)
        self.v = self._vel(0.0)
        self.a = np.zeros((N, 3))

    def _vel(self, t):
        vh = self.speed[:, None] * np.stack([np.cos(self.psi), np.sin(self.psi)], 1)
        vz = self.vz_amp * np.sin(self.vz_w * t + self.vz_ph)
        return np.column_stack([vh, vz])

    def step(self, t, dt, blue_p):
        cfg = self.cfg
        m = self.mode
        a_lat = np.zeros(self.N)
        a_lat = np.where(m == 'turn', self.turn_a, a_lat)
        a_lat = np.where(m == 'weave',
                         self.weave_A * np.sin(self.weave_w * t + self.weave_ph), a_lat)
        # Poisson bang-bang jinks, mean dwell 1.5 s
        flip = self.rng.random(self.N) < dt / 1.5
        self.jink_sign = np.where(flip, -self.jink_sign, self.jink_sign)
        a_lat = np.where(m == 'jink', self.jink_sign * cfg.at_max, a_lat)
        # Reactive break turn: max lateral accel away from the interceptor
        rel = self.p - blue_p
        R = _norm(rel)
        n = np.stack([-np.sin(self.psi), np.cos(self.psi)], 1)
        start = (m == 'break') & (~self.breaking) & (R < self.break_R)
        side = np.sign(np.sum(n * rel[:, :2], 1))
        side = np.where(side == 0, 1.0, side)
        self.break_sign = np.where(start, side, self.break_sign)
        self.breaking = (self.breaking | start) & (R < 1.5 * self.break_R)
        a_lat = np.where((m == 'break') & self.breaking,
                         self.break_sign * cfg.at_max, a_lat)

        self.a_lat = a_lat
        self.psi = self.psi + a_lat / np.maximum(self.speed, EPS) * dt
        v_new = self._vel(t + dt)
        alt = -self.p[:, 2]
        v_new[:, 2] = np.where((alt < 10) & (v_new[:, 2] > 0), -np.abs(v_new[:, 2]), v_new[:, 2])
        v_new[:, 2] = np.where((alt > 60) & (v_new[:, 2] < 0), np.abs(v_new[:, 2]), v_new[:, 2])
        self.a = (v_new - self.v) / dt
        self.v = v_new
        self.p = self.p + self.v * dt


# ════════════════════════════════════════════════════════════════════
#  Estimators (batched, independent per axis, shared covariance over axes)
# ════════════════════════════════════════════════════════════════════

class KalmanTracker:
    def __init__(self, N, order, dt, q):
        self.N, self.n, self.dt = N, order, dt
        if order == 2:
            self.F = np.array([[1, dt], [0, 1.0]])
            self.Q = q * np.array([[dt ** 3 / 3, dt ** 2 / 2], [dt ** 2 / 2, dt]])
        else:
            self.F = np.array([[1, dt, dt ** 2 / 2], [0, 1, dt], [0, 0, 1.0]])
            self.Q = q * np.array([[dt ** 5 / 20, dt ** 4 / 8, dt ** 3 / 6],
                                   [dt ** 4 / 8, dt ** 3 / 3, dt ** 2 / 2],
                                   [dt ** 3 / 6, dt ** 2 / 2, dt]])
        self.X = np.zeros((N, 3, order))
        self.P = np.zeros((N, order, order))
        self.init = np.zeros(N, bool)

    def step(self, z, valid, sigma):
        # Predict (only initialised tracks)
        Xp = self.X @ self.F.T
        Pp = self.F @ self.P @ self.F.T + self.Q
        ini = self.init[:, None, None]
        self.X = np.where(ini, Xp, self.X)
        self.P = np.where(ini, Pp, self.P)
        # Initialise new tracks
        new = valid & ~self.init
        if new.any():
            self.X[new] = 0.0
            self.X[new, :, 0] = z[new]
            P0 = np.diag([sigma[new].mean() ** 2 + 1e-3, 10.0 ** 2] +
                         ([5.0 ** 2] if self.n == 3 else []))
            self.P[new] = P0
            self.P[new, 0, 0] = sigma[new] ** 2
            self.init |= new
        upd = valid & ~new & self.init
        if upd.any():
            P = self.P[upd]
            S = P[:, 0, 0] + sigma[upd] ** 2
            K = P[:, :, 0] / S[:, None]
            innov = z[upd] - self.X[upd, :, 0]
            self.X[upd] += innov[:, :, None] * K[:, None, :]
            self.P[upd] = P - K[:, :, None] * P[:, 0, :][:, None, :]

    def state(self, horizon=0.0):
        p = self.X[:, :, 0].copy()
        v = self.X[:, :, 1].copy()
        a = self.X[:, :, 2].copy() if self.n == 3 else np.zeros_like(p)
        if horizon > 0:
            p = p + v * horizon + 0.5 * a * horizon ** 2
            v = v + a * horizon
        return p, v, a


class FDTracker:
    """Conference-style estimator: raw position + EMA of finite differences."""

    def __init__(self, N, dt, tau):
        self.dt, self.alpha = dt, min(1.0, dt / tau)
        self.p = np.zeros((N, 3))
        self.v = np.zeros((N, 3))
        self.init = np.zeros(N, bool)

    def step(self, z, valid, sigma):
        upd = valid & self.init
        vraw = (z - self.p) / self.dt
        self.v = np.where(upd[:, None], (1 - self.alpha) * self.v + self.alpha * vraw, self.v)
        # coast position when no measurement
        self.p = np.where(valid[:, None], z, np.where(self.init[:, None],
                                                      self.p + self.v * self.dt, self.p))
        self.init |= valid

    def state(self, horizon=0.0):
        return self.p + self.v * horizon, self.v.copy(), np.zeros_like(self.p)


# ════════════════════════════════════════════════════════════════════
#  Guidance laws  →  return ('vel', v_cmd) or ('acc', a_cmd)
# ════════════════════════════════════════════════════════════════════

def guidance(law: LawConfig, cfg: SimConfig, pb, vb, pt, vt, at):
    r = pt - pb
    rh = _unit(r)
    R = _norm(r)
    vmax = cfg.v_max
    name = law.name

    if name == 'pp':
        return 'vel', vmax * rh

    if name in ('pn', 'apn'):
        vr = vt - vb
        omega = np.cross(r, vr) / np.maximum(R ** 2, EPS)[:, None]
        Vc = np.maximum(-np.sum(vr * rh, 1), 1.0)
        a_lat = law.N * Vc[:, None] * np.cross(omega, rh)
        if name == 'apn':
            at_perp = at - np.sum(at * rh, 1)[:, None] * rh
            a_lat = a_lat + 0.5 * law.N * at_perp
        sp = _norm(vb)
        u = np.where((sp > 2.0)[:, None], _unit(vb), rh)
        a_ax = ((vmax - sp) / cfg.tau_v)[:, None] * u
        return 'acc', a_lat + a_ax

    if name == 'vedic_c':
        # Exactly Algorithm 1 of the SPACE 2026 paper
        L = law.lead
        tti0 = R / vmax
        ppred = pt + vt * (tti0 * L)[:, None]
        tti1 = _norm(ppred - pb) / vmax
        pstar = pt + vt * (tti1 * L)[:, None]
        vdir = _unit(pstar - pb) * vmax
        gam = np.clip((law.tau_crit - tti1) / law.tau_crit, 0.0, 1.0)[:, None]
        vbl = (1 - gam) * vdir + gam * vt
        vcmd = _unit(vbl) * vmax
        vcmd = np.where(_norm(vbl)[:, None] < 1e-6, vdir, vcmd)
        if law.energy_floor:
            Er = _norm(vt) / vmax
            cond = (Er > 0.85) & (pb[:, 2] > -cfg.h_tactical)
            vcmd[:, 2] = np.where(cond, np.minimum(0.0, vcmd[:, 2]), vcmd[:, 2])
        return 'vel', vcmd

    if name == 'vedic_x':
        # ── (1) time-to-intercept ──
        if law.exact_tti:
            tau = tti_exact(r, vt, vmax, lead=1.0)
            lead = 1.0
        else:
            tau = tti_fixed_point(r, vt, vmax, lead=law.lead, iters=1)
            lead = law.lead
        # ── (2) predicted intercept point (Singer-bounded accel term) ──
        pstar = pt + lead * vt * tau[:, None]
        if law.accel_pred:
            pstar = pstar + singer_disp(at, tau, law.tau_m)
            # one geometric refinement of tau with the accel term
            tau = _norm(pstar - pb) / vmax
            pstar = pt + lead * vt * tau[:, None] + singer_disp(at, tau, law.tau_m)
        v_far = _unit(pstar - pb) * vmax

        # ── (3) terminal phase ──
        if law.terminal == 'none':
            vcmd = v_far
        else:
            gam = np.clip((law.tau_crit - tau) / law.tau_crit, 0.0, 1.0)[:, None]
            if law.terminal == 'heading':           # conference corridor denial
                v_term = vt
            else:                                   # LOS-perpendicular matching
                vt_eff = vt + (at * cfg.tau_v if law.accel_ff else 0.0)
                vperp = vt_eff - np.sum(vt_eff * rh, 1)[:, None] * rh
                vp_n = _norm(vperp)
                vperp = vperp * np.minimum(1.0, 0.95 * vmax / np.maximum(vp_n, EPS))[:, None]
                v_close = np.sqrt(np.maximum(vmax ** 2 - np.sum(vperp ** 2, 1), 0.0))
                v_term = vperp + v_close[:, None] * rh
            vbl = (1 - gam) * v_far + gam * v_term
            vcmd = _unit(vbl) * vmax
            vcmd = np.where(_norm(vbl)[:, None] < 1e-6, v_far, vcmd)
        if law.energy_floor:
            Er = _norm(vt) / vmax
            cond = (Er > 0.85) & (pb[:, 2] > -cfg.h_tactical) & (tau > law.tau_crit)
            vcmd[:, 2] = np.where(cond, np.minimum(0.0, vcmd[:, 2]), vcmd[:, 2])
        return 'vel', vcmd

    raise ValueError(name)


# ════════════════════════════════════════════════════════════════════
#  Monte Carlo runner
# ════════════════════════════════════════════════════════════════════

def run_batch(law: LawConfig, cfg: SimConfig, modes, N=500, seed=0, record=False):
    """
    Simulate N engagements. `modes` is a str (same for all) or array of str.
    Common random numbers: same seed -> identical geometries across laws.
    """
    rng = np.random.default_rng(seed)
    if isinstance(modes, str):
        modes = np.array([modes] * N)
    tg = Targets(N, cfg, modes, rng)
    srng = np.random.default_rng(seed + 10_000)      # sensor noise stream

    dt = cfg.dt
    k_g = max(1, int(round(1.0 / (cfg.guidance_hz * dt))))
    dt_g = k_g * dt
    d_steps = int(round(cfg.latency / dt))
    steps = int(cfg.t_max / dt)

    pb = np.zeros((N, 3)); pb[:, 2] = -cfg.blue_alt0
    vb = np.zeros((N, 3))
    ab = np.zeros((N, 3))

    if law.estimator == 'fd':
        est = FDTracker(N, dt_g, cfg.fd_tau)
    elif law.estimator == 'cv':
        est = KalmanTracker(N, 2, dt_g, cfg.q_cv)
    else:
        est = KalmanTracker(N, 3, dt_g, cfg.q_ca)

    hist = [tg.p.copy()] * (d_steps + 1)               # latency buffer
    mode_out, cmd = 'vel', np.zeros((N, 3))

    active = np.ones(N, bool)
    captured = np.zeros(N, bool)
    t_cap = np.full(N, np.nan)
    min_R = _norm(tg.p - pb)
    engaged = np.zeros(N, bool)
    passed = np.zeros(N, bool)
    first_pass = np.full(N, np.nan)
    effort = np.zeros(N)
    peak_a = np.zeros(N)
    prevR = min_R.copy()
    rec = {'pb': [], 'pt': [], 't': []} if record else None

    for k in range(steps):
        t = k * dt
        # ── Sensor + estimator + guidance @ guidance_hz ──
        if k % k_g == 0:
            pt_meas_true = hist[0]
            Rm = _norm(pt_meas_true - pb)
            sigma = cfg.sigma0 + cfg.sigma1 * Rm
            valid = (srng.random(N) > cfg.p_drop) & (Rm < cfg.sensor_range)
            z = pt_meas_true + srng.standard_normal((N, 3)) * sigma[:, None]
            est.step(z, valid, sigma)
            hz = cfg.latency if law.latency_comp else 0.0
            if law.estimator == 'fd' and not law.latency_comp:
                hz = 0.0
            pt_h, vt_h, at_h = est.state(horizon=hz)
            mode_out, cmd = guidance(law, cfg, pb, vb, pt_h, vt_h, at_h)

        # ── Inner loops ──
        if mode_out == 'vel':
            a_cmd = (cmd - vb) / cfg.tau_v
        else:
            a_cmd = cmd.copy()
        alt = -pb[:, 2]
        a_cmd[:, 2] = np.where(alt < cfg.h_min, np.minimum(a_cmd[:, 2], -5.0), a_cmd[:, 2])
        a_cmd = _sat(a_cmd, cfg.a_max)
        ab = ab + (a_cmd - ab) * (dt / cfg.tau_a)
        vb_new = vb + ab * dt
        vb_new = _sat(vb_new, cfg.v_max)
        vb_new[:, 2] = np.clip(vb_new[:, 2], -cfg.vz_max, cfg.vz_max)
        a_eff = (vb_new - vb) / dt
        pb_old, pt_old = pb, tg.p.copy()
        vb = np.where(active[:, None], vb_new, vb)
        pb = np.where(active[:, None], pb + vb * dt, pb)
        tg.step(t, dt, pb)
        hist.append(tg.p.copy()); hist.pop(0)

        # ── Metrics (sub-step closest approach) ──
        r0 = pt_old - pb_old
        r1 = tg.p - pb
        dr = r1 - r0
        s = np.clip(-np.sum(r0 * dr, 1) / np.maximum(np.sum(dr * dr, 1), EPS), 0, 1)
        Rss = _norm(r0 + s[:, None] * dr)
        R = _norm(r1)
        an = _norm(a_eff)
        effort += np.where(active, an ** 2 * dt, 0.0)
        peak_a = np.where(active, np.maximum(peak_a, an), peak_a)
        min_R = np.where(active, np.minimum(min_R, Rss), min_R)

        newcap = active & ~captured & (Rss <= cfg.r_capture)
        t_cap = np.where(newcap, t + s * dt, t_cap)
        captured |= newcap

        engaged |= (Rss < cfg.r_engage)
        opening = engaged & ~passed & (R > prevR)
        first_pass = np.where(opening, min_R, first_pass)
        passed |= opening
        # stop captured runs once the capturing pass is over
        active &= ~(captured & (R > prevR))
        prevR = R
        if record:
            rec['pb'].append(pb.copy()); rec['pt'].append(tg.p.copy()); rec['t'].append(t)
        if not active.any():
            break

    first_pass = np.where(np.isnan(first_pass), min_R, first_pass)
    out = dict(captured=captured, t_cap=t_cap, min_R=min_R, first_pass=first_pass,
               effort=effort, peak_a=peak_a, modes=modes)
    if record:
        out['rec'] = {k: np.array(v) for k, v in rec.items()}
    return out


def summarize(res):
    c = res['captured']
    tc = res['t_cap'][c]
    fp = res['first_pass']
    return dict(
        p_capture=float(c.mean()),
        t_capture_median=float(np.median(tc)) if c.any() else float('nan'),
        t_capture_p90=float(np.percentile(tc, 90)) if c.any() else float('nan'),
        first_pass_median=float(np.median(fp)),
        first_pass_p90=float(np.percentile(fp, 90)),
        p_first_pass_hit=float((fp <= 1.0).mean()),
        effort_median=float(np.median(res['effort'])),
        n=int(len(c)),
    )


def wilson(p, n, z=1.96):
    """95% Wilson score interval half-width-ish bounds."""
    den = 1 + z * z / n
    c = (p + z * z / (2 * n)) / den
    h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return c - h, c + h


# ════════════════════════════════════════════════════════════════════
#  Law registry
# ════════════════════════════════════════════════════════════════════

def law_registry():
    X = LawConfig(name='vedic_x', estimator='ca')
    return {
        'PP':            LawConfig(name='pp', estimator='cv'),
        'PN (N=4)':      LawConfig(name='pn', estimator='cv', N=4.0),
        'APN (N=4)':     LawConfig(name='apn', estimator='ca', N=4.0),
        'VEDIC-C (FD)':  LawConfig(name='vedic_c', estimator='fd', latency_comp=False),
        'VEDIC-C (KF)':  LawConfig(name='vedic_c', estimator='cv'),
        'VEDIC-X':       X,
    }


def ablation_registry():
    X = LawConfig(name='vedic_x', estimator='ca')
    return {
        'VEDIC-X (full)':           X,
        'w/o accel. prediction':    replace(X, accel_pred=False, accel_ff=False, estimator='cv'),
        'w/o exact TTI':            replace(X, exact_tti=False),
        'w/o terminal phase':       replace(X, terminal='none'),
        'conf. corridor denial':    replace(X, terminal='heading'),
        'w/o accel. feed-forward':  replace(X, accel_ff=False),
        'w/o latency comp.':        replace(X, latency_comp=False),
    }
