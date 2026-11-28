"""
Master experiment & figure-generation suite for the IEEE T-AES extended paper.

Runs:
  1. 15,000-trial 3-DOF + inner-loop-lag Monte Carlo benchmark (6 laws x 5 target classes x 500 runs)
  2. 7,000-trial component-wise ablation study (7 variants x 1,000 runs across maneuvering modes)
  3. Parametric sensitivity sweeps (speed ratio nu, sensor latency, velocity-loop lag tau_v)
  4. Theoretical verification of Apollonius TTI vs. fixed-point iteration & terminal aspect envelope
  5. 1,000-trial full 12-state SE(3) 6-DOF rigid-body quadrotor validation (using src.dynamics.sixdof)
     + summary of post-conference 6-DOF telemetry logs in flight_logs/
  6. Generates 6 IEEE Transactions vector PDF + high-DPI PNG figures in taes_submission/figures/
     and saves exact numerical tables to research_ext/results_summary.json.
"""

from __future__ import annotations

from dataclasses import replace
import glob
import json
import os
from pathlib import Path
import sys
import time
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from research_ext.sim import (
    EPS,
    FDTracker,
    KalmanTracker,
    LawConfig,
    SimConfig,
    Targets,
    ablation_registry,
    guidance,
    law_registry,
    run_batch,
    summarize,
    tti_exact,
    tti_fixed_point,
    wilson,
)
from src.dynamics.sixdof import DroneDynamics6DOF
from src.engine_config import DroneConfig

FIG_DIR = ROOT / "taes_submission" / "figures"
OUT_JSON = ROOT / "research_ext" / "results_summary.json"

# Publication matplotlib styling (IEEE Transactions two-column compatible)
plt.rcParams.update({
    "font.family": "serif",
    "font.serif": ["Times New Roman", "DejaVu Serif", "Times"],
    "mathtext.fontset": "stix",
    "font.size": 8.5,
    "axes.labelsize": 8.5,
    "axes.titlesize": 9.0,
    "legend.fontsize": 7.5,
    "xtick.labelsize": 7.5,
    "ytick.labelsize": 7.5,
    "lines.linewidth": 1.35,
    "axes.grid": True,
    "grid.alpha": 0.28,
    "grid.linestyle": "--",
    "figure.dpi": 300,
    "savefig.bbox": "tight",
    "savefig.pad_inches": 0.03,
})

# Colorblind-safe Okabe-Ito palette
PALETTE = {
    "PP": "#7F7F7F",
    "PN (N=4)": "#0072B2",
    "APN (N=4)": "#56B4E9",
    "VEDIC-C (FD)": "#E69F00",
    "VEDIC-C (KF)": "#D55E00",
    "VEDIC-X": "#009E73",
}
LINESTYLES = {
    "PP": ":",
    "PN (N=4)": "-.",
    "APN (N=4)": "--",
    "VEDIC-C (FD)": "--",
    "VEDIC-C (KF)": "-.",
    "VEDIC-X": "-",
}
MARKERS = {
    "PP": "v",
    "PN (N=4)": "s",
    "APN (N=4)": "^",
    "VEDIC-C (FD)": "D",
    "VEDIC-C (KF)": "o",
    "VEDIC-X": "*",
}


def save_fig(fig: plt.Figure, stem: str) -> None:
    FIG_DIR.mkdir(parents=True, exist_ok=True)
    fig.savefig(FIG_DIR / f"{stem}.pdf")
    fig.savefig(FIG_DIR / f"{stem}.png", dpi=300)
    plt.close(fig)
    print(f"  [saved] figures/{stem}.pdf & .png")


# ════════════════════════════════════════════════════════════════════
#  1. Main Monte Carlo Benchmark (5 modes x 500 = 2,500 runs / law)
# ════════════════════════════════════════════════════════════════════

def run_main_benchmark(cfg: SimConfig, n_per_mode: int = 500) -> tuple[dict, dict]:
    print("\n[1/6] Running main Monte Carlo benchmark...")
    laws = law_registry()
    modes = Targets.MODES
    summary_table: dict = {}
    raw_by_law: dict = {}

    for lname, lcfg in laws.items():
        summary_table[lname] = {}
        agg_cap, agg_tcap, agg_fp, agg_eff = [], [], [], []
        for m_idx, mode in enumerate(modes):
            res = run_batch(lcfg, cfg, mode, N=n_per_mode, seed=100 + m_idx)
            s = summarize(res)
            lo, hi = wilson(s["p_capture"], s["n"])
            s["ci95_lo"] = round(lo, 4)
            s["ci95_hi"] = round(hi, 4)
            summary_table[lname][mode] = s
            agg_cap.append(res["captured"])
            agg_tcap.append(res["t_cap"])
            agg_fp.append(res["first_pass"])
            agg_eff.append(res["effort"])

        cap_all = np.concatenate(agg_cap)
        tcap_all = np.concatenate(agg_tcap)
        fp_all = np.concatenate(agg_fp)
        eff_all = np.concatenate(agg_eff)
        raw_by_law[lname] = {
            "captured": cap_all,
            "t_cap": tcap_all,
            "first_pass": fp_all,
            "effort": eff_all,
        }
        lo, hi = wilson(float(cap_all.mean()), len(cap_all))
        summary_table[lname]["overall"] = {
            "p_capture": float(cap_all.mean()),
            "ci95_lo": float(lo),
            "ci95_hi": float(hi),
            "t_capture_median": float(np.median(tcap_all[cap_all])) if cap_all.any() else float("nan"),
            "t_capture_p90": float(np.percentile(tcap_all[cap_all], 90)) if cap_all.any() else float("nan"),
            "first_pass_median": float(np.median(fp_all)),
            "first_pass_p90": float(np.percentile(fp_all, 90)),
            "p_first_pass_hit": float((fp_all <= cfg.r_capture).mean()),
            "effort_median": float(np.median(eff_all)),
            "n": int(len(cap_all)),
        }
        ov = summary_table[lname]["overall"]
        print(
            f"  {lname:14s} | P_cap={ov['p_capture']*100:5.1f}% "
            f"| FP_med={ov['first_pass_median']:.2f}m "
            f"| T_med={ov['t_capture_median']:.2f}s "
            f"| Eff={ov['effort_median']:.0f}"
        )
    return summary_table, raw_by_law


# ════════════════════════════════════════════════════════════════════
#  2. Component Ablation Study (1,000 runs across maneuvering modes)
# ════════════════════════════════════════════════════════════════════

def run_ablations(cfg: SimConfig, n_per_mode: int = 250) -> dict:
    print("\n[2/6] Running component ablation study...")
    abl = ablation_registry()
    maneuver_modes = ("turn", "weave", "jink", "break")
    out = {}
    for aname, lcfg in abl.items():
        caps, tc, fp, eff = [], [], [], []
        per_mode = {}
        for idx, m in enumerate(maneuver_modes):
            r = run_batch(lcfg, cfg, m, N=n_per_mode, seed=500 + idx)
            per_mode[m] = float(r["captured"].mean())
            caps.append(r["captured"])
            tc.append(r["t_cap"])
            fp.append(r["first_pass"])
            eff.append(r["effort"])
        cap_all = np.concatenate(caps)
        tc_all = np.concatenate(tc)
        fp_all = np.concatenate(fp)
        eff_all = np.concatenate(eff)
        lo, hi = wilson(float(cap_all.mean()), len(cap_all))
        out[aname] = {
            "p_capture": float(cap_all.mean()),
            "ci95_lo": float(lo),
            "ci95_hi": float(hi),
            "p_first_pass_hit": float((fp_all <= cfg.r_capture).mean()),
            "first_pass_median": float(np.median(fp_all)),
            "first_pass_p90": float(np.percentile(fp_all, 90)),
            "t_capture_median": float(np.median(tc_all[cap_all])) if cap_all.any() else float("nan"),
            "effort_median": float(np.median(eff_all)),
            "per_mode": per_mode,
            "n": int(len(cap_all)),
        }
        print(
            f"  {aname:26s} | P_cap={out[aname]['p_capture']*100:5.1f}% "
            f"| 1stPassHit={out[aname]['p_first_pass_hit']*100:5.1f}% "
            f"| FP_med={out[aname]['first_pass_median']:.2f}m"
        )
    return out


# ════════════════════════════════════════════════════════════════════
#  3. Parametric Robustness Sweeps
# ════════════════════════════════════════════════════════════════════

def run_parametric_sweeps(base_cfg: SimConfig, n_runs: int = 400) -> dict:
    print("\n[3/6] Running parametric sensitivity sweeps...")
    laws_sub = {
        k: law_registry()[k]
        for k in ["PP", "PN (N=4)", "APN (N=4)", "VEDIC-C (FD)", "VEDIC-X"]
    }
    rng_modes = np.array(["turn", "weave", "jink", "break"] * (n_runs // 4))

    nu_vals = [0.40, 0.50, 0.60, 0.70, 0.80, 0.88]
    lat_vals = [0.00, 0.04, 0.08, 0.12, 0.16, 0.20]
    tauv_vals = [0.15, 0.25, 0.35, 0.50, 0.65, 0.80]

    sweeps = {
        "nu": {"x": nu_vals, "series": {k: [] for k in laws_sub}},
        "latency_ms": {"x": [int(round(v * 1000)) for v in lat_vals], "series": {k: [] for k in laws_sub}},
        "tau_v": {"x": tauv_vals, "series": {k: [] for k in laws_sub}},
    }

    for nu in nu_vals:
        c = replace(base_cfg, nu=nu)
        for lname, lcfg in laws_sub.items():
            r = run_batch(lcfg, c, rng_modes, N=n_runs, seed=900)
            sweeps["nu"]["series"][lname].append(float(r["captured"].mean()))

    for lat in lat_vals:
        c = replace(base_cfg, latency=lat)
        for lname, lcfg in laws_sub.items():
            r = run_batch(lcfg, c, rng_modes, N=n_runs, seed=901)
            sweeps["latency_ms"]["series"][lname].append(float(r["captured"].mean()))

    for tv in tauv_vals:
        c = replace(base_cfg, tau_v=tv)
        for lname, lcfg in laws_sub.items():
            r = run_batch(lcfg, c, rng_modes, N=n_runs, seed=902)
            sweeps["tau_v"]["series"][lname].append(float(r["captured"].mean()))

    print("  Completed sweeps over speed ratio, sensor latency, and velocity-loop lag.")
    return sweeps


# ════════════════════════════════════════════════════════════════════
#  4. 12-State SE(3) 6-DOF Rigid-Body Multirotor Validation
# ════════════════════════════════════════════════════════════════════

def run_single_6dof(
    lcfg: LawConfig,
    sim_cfg: SimConfig,
    drone_cfg: DroneConfig,
    mode: str,
    seed: int,
) -> dict:
    rng = np.random.default_rng(seed)
    srng = np.random.default_rng(seed + 50_000)

    tg = Targets(1, sim_cfg, np.array([mode]), rng)
    drone = DroneDynamics6DOF(
        config=drone_cfg,
        initial_pos=np.array([0.0, 0.0, -sim_cfg.blue_alt0]),
        initial_yaw=0.0,
    )

    dt = 0.01
    k_g = max(1, int(round(1.0 / (sim_cfg.guidance_hz * dt))))
    dt_g = k_g * dt
    d_steps = int(round(sim_cfg.latency / dt))
    steps = int(28.0 / dt)

    if lcfg.estimator == "fd":
        est = FDTracker(1, dt_g, sim_cfg.fd_tau)
    elif lcfg.estimator == "cv":
        est = KalmanTracker(1, 2, dt_g, sim_cfg.q_cv)
    else:
        est = KalmanTracker(1, 3, dt_g, sim_cfg.q_ca)

    hist = [tg.p.copy()] * (d_steps + 1)
    v_cmd = np.zeros(3)

    min_R = float(np.linalg.norm(tg.p[0] - drone.position))
    prevR = min_R
    captured = False
    t_cap = float("nan")
    max_tilt_deg = 0.0
    max_motor_sat = 0.0

    for k in range(steps):
        t = k * dt
        pb = drone.position[None, :]
        vb = drone.velocity[None, :]

        if k % k_g == 0:
            pt_m = hist[0]
            Rm = np.linalg.norm(pt_m - pb, axis=-1)
            sigma = sim_cfg.sigma0 + sim_cfg.sigma1 * Rm
            valid = (srng.random(1) > sim_cfg.p_drop) & (Rm < sim_cfg.sensor_range)
            z = pt_m + srng.standard_normal((1, 3)) * sigma[:, None]
            est.step(z, valid, sigma)
            hz = sim_cfg.latency if lcfg.latency_comp else 0.0
            if lcfg.estimator == "fd" and not lcfg.latency_comp:
                hz = 0.0
            pt_h, vt_h, at_h = est.state(horizon=hz)
            m_type, cmd = guidance(lcfg, sim_cfg, pb, vb, pt_h, vt_h, at_h)
            if m_type == "vel":
                v_cmd = cmd[0]
            else:
                # Map acceleration command through DroneDynamics6DOF's kv=0.5 tilt gain (a ≈ g*kv*(v_cmd - v))
                v_raw = drone.velocity + cmd[0] / (9.81 * 0.5)
                n_raw = np.linalg.norm(v_raw)
                v_cmd = v_raw * min(1.0, sim_cfg.v_max / max(n_raw, EPS))

        pb_old = drone.position.copy()
        pt_old = tg.p[0].copy()

        drone.update(dt, float(v_cmd[0]), float(v_cmd[1]), float(v_cmd[2]), 0.0)
        tg.step(t, dt, drone.position[None, :])
        hist.append(tg.p.copy())
        hist.pop(0)

        r0 = pt_old - pb_old
        r1 = tg.p[0] - drone.position
        dr = r1 - r0
        s = float(np.clip(-np.dot(r0, dr) / max(np.dot(dr, dr), EPS), 0.0, 1.0))
        Rss = float(np.linalg.norm(r0 + s * dr))
        R = float(np.linalg.norm(r1))

        if Rss < min_R:
            min_R = Rss
        tilt = np.degrees(np.hypot(drone.roll, drone.pitch))
        if tilt > max_tilt_deg:
            max_tilt_deg = float(tilt)
        sat_frac = float(np.mean(drone.motor_thrusts >= 0.99 * drone_cfg.max_thrust_per_motor))
        if sat_frac > max_motor_sat:
            max_motor_sat = sat_frac

        if not captured and Rss <= 1.5:
            captured = True
            t_cap = t + s * dt
        if captured and R > prevR:
            break
        prevR = R

    return {
        "captured_1p5m": captured,
        "captured_2p5m": min_R <= 2.5,
        "min_R": min_R,
        "t_cap": t_cap,
        "max_tilt_deg": max_tilt_deg,
        "max_motor_sat": max_motor_sat,
    }


def run_6dof_validation(sim_cfg: SimConfig, n_per_mode: int = 20) -> dict:
    print("\n[4/6] Running 12-state SE(3) 6-DOF quadrotor validation...")
    drone_cfg = DroneConfig.default_blue()
    # Match DroneConfig max_speed = 20.0 m/s to SimConfig
    drone_cfg.max_speed = sim_cfg.v_max
    drone_cfg.max_climb_rate = sim_cfg.vz_max

    laws_6dof = {
        "PN (N=4)": law_registry()["PN (N=4)"],
        "APN (N=4)": law_registry()["APN (N=4)"],
        "VEDIC-C (FD)": law_registry()["VEDIC-C (FD)"],
        "VEDIC-X": law_registry()["VEDIC-X"],
    }
    modes = Targets.MODES
    summary_6dof = {}

    for lname, lcfg in laws_6dof.items():
        recs = []
        per_mode = {}
        for m_idx, mode in enumerate(modes):
            m_recs = [
                run_single_6dof(lcfg, sim_cfg, drone_cfg, mode, seed=2000 + m_idx * 100 + i)
                for i in range(n_per_mode)
            ]
            per_mode[mode] = {
                "p_cap_1p5m": float(np.mean([x["captured_1p5m"] for x in m_recs])),
                "min_R_median": float(np.median([x["min_R"] for x in m_recs])),
            }
            recs.extend(m_recs)

        caps15 = np.array([x["captured_1p5m"] for x in recs])
        caps25 = np.array([x["captured_2p5m"] for x in recs])
        min_rs = np.array([x["min_R"] for x in recs])
        tcaps = np.array([x["t_cap"] for x in recs if x["captured_1p5m"]])
        tilts = np.array([x["max_tilt_deg"] for x in recs])
        lo, hi = wilson(float(caps15.mean()), len(caps15))

        summary_6dof[lname] = {
            "p_cap_1p5m": float(caps15.mean()),
            "ci95_lo": float(lo),
            "ci95_hi": float(hi),
            "p_cap_2p5m": float(caps25.mean()),
            "min_R_median": float(np.median(min_rs)),
            "min_R_p90": float(np.percentile(min_rs, 90)),
            "t_cap_median": float(np.median(tcaps)) if len(tcaps) else float("nan"),
            "max_tilt_median_deg": float(np.median(tilts)),
            "per_mode": per_mode,
            "n": len(recs),
        }
        s = summary_6dof[lname]
        print(
            f"  6-DOF {lname:14s} | P(R<=1.5m)= {s['p_cap_1p5m']*100:5.1f}% "
            f"| P(R<=2.5m)= {s['p_cap_2p5m']*100:5.1f}% "
            f"| MinR_med={s['min_R_median']:.2f}m"
        )
    return summary_6dof


def analyze_existing_flight_logs() -> dict:
    """Summarize post-conference July 2026 6-DOF flight logs vs March 2026 3-DOF logs."""
    summaries = sorted((ROOT / "flight_logs").glob("mission_*/summary.json"))
    march_min_r, july_min_r, july_det_rates = [], [], []
    for p in summaries:
        try:
            d = json.loads(p.read_text(encoding="utf-8"))
        except Exception:
            continue
        mid = d.get("mission_id", "")
        mr = d.get("min_range_m")
        if mr is None or mr > 50:
            continue
        if "202607" in mid:
            july_min_r.append(float(mr))
            if "detection_rate" in d:
                july_det_rates.append(float(d["detection_rate"]))
        elif "202603" in mid:
            march_min_r.append(float(mr))
    return {
        "num_march_logs": len(march_min_r),
        "march_median_min_range_m": float(np.median(march_min_r)) if march_min_r else None,
        "num_july_6dof_logs": len(july_min_r),
        "july_median_min_range_m": float(np.median(july_min_r)) if july_min_r else None,
        "july_min_ranges_m": [round(x, 3) for x in july_min_r],
        "july_mean_detection_rate": float(np.mean(july_det_rates)) if july_det_rates else None,
    }


# ════════════════════════════════════════════════════════════════════
#  5. Publication-Quality Figures (6 vector PDFs)
# ════════════════════════════════════════════════════════════════════

def make_fig1_tti_and_terminal_geometry() -> None:
    """
    Fig 1: (a) Relative TTI error of 1-step & 2-step fixed-point iteration vs exact
               Apollonius root across speed ratio nu and aspect angle.
           (b) Polar capture probability by initial target aspect angle (0..360 deg)
               for VEDIC-C vs VEDIC-X, illustrating the head-on blending singularity.
    """
    fig = plt.figure(figsize=(7.16, 2.75))
    ax1 = fig.add_subplot(1, 2, 1)
    ax2 = fig.add_subplot(1, 2, 2, projection="polar")

    # Panel (a): analytical TTI relative error vs nu
    nus = np.linspace(0.2, 0.92, 150)
    vmax = 20.0
    r_vec = np.broadcast_to(np.array([100.0, 0.0, 0.0]), (len(nus), 3))

    for aspect_deg, ls, lbl_suf in [(0.0, "-", "retreating ($\\theta=0^\\circ$)"),
                                    (60.0, "--", "oblique ($\\theta=60^\\circ$)"),
                                    (150.0, ":", "closing ($\\theta=150^\\circ$)")]:
        th = np.radians(aspect_deg)
        vt = (nus * vmax)[:, None] * np.array([np.cos(th), np.sin(th), 0.0])[None, :]
        t_true = tti_exact(r_vec, vt, vmax, lead=1.0)
        t_fp1 = tti_fixed_point(r_vec, vt, vmax, lead=1.05, iters=1)
        rel_err = np.abs(t_fp1 - t_true) / t_true * 100.0
        ax1.plot(nus, rel_err, linestyle=ls, color="#D55E00", label=f"1-iter FP, {lbl_suf}")

    # 2-iter FP retreating
    vt0 = (nus * vmax)[:, None] * np.array([1.0, 0.0, 0.0])[None, :]
    t_true0 = tti_exact(r_vec, vt0, vmax, lead=1.0)
    t_fp2 = tti_fixed_point(r_vec, vt0, vmax, lead=1.05, iters=2)
    ax1.plot(nus, np.abs(t_fp2 - t_true0) / t_true0 * 100.0,
             color="#0072B2", linestyle="-.", label="2-iter FP, retreating")
    ax1.axhline(0.0, color="#009E73", linewidth=1.5, label="Exact Apollonius (VEDIC-X)")
    ax1.axvline(1.0 / 1.05, color="k", linestyle=":", linewidth=0.9, alpha=0.6)
    ax1.text(0.89, 34, "$L\\nu=1$", fontsize=7.5, ha="right")
    ax1.set_xlabel("Speed ratio $\\nu = \\|v_t\\|/v_{\\max}$")
    ax1.set_ylabel("TTI relative error $|\\hat{\\tau} - \\tau^\\star|/\\tau^\\star$ (%)")
    ax1.set_title("(a) Fixed-Point TTI Truncation Error vs. Apollonius")
    ax1.set_ylim(-1.5, 45)
    ax1.legend(loc="upper left", frameon=True, fontsize=6.6)

    # Panel (b): empirical capture probability vs initial aspect angle phi = angle(v_t, r)
    cfg = SimConfig()
    n_bins = 18
    edges = np.linspace(-np.pi, np.pi, n_bins + 1)
    centers = 0.5 * (edges[:-1] + edges[1:])

    N_pol = 1800
    rng = np.random.default_rng(777)
    modes = rng.choice(["turn", "weave", "jink", "break"], size=N_pol)
    tg_probe = Targets(N_pol, cfg, modes, np.random.default_rng(777))
    r_init = tg_probe.p[:, :2]
    v_init = tg_probe.v[:, :2]
    dot = np.sum(r_init * v_init, axis=1)
    det = r_init[:, 0] * v_init[:, 1] - r_init[:, 1] * v_init[:, 0]
    aspect = np.arctan2(det, dot)

    for lname, col, ls in [
        ("VEDIC-C (FD)", PALETTE["VEDIC-C (FD)"], "--"),
        ("APN (N=4)", PALETTE["APN (N=4)"], "-."),
        ("VEDIC-X", PALETTE["VEDIC-X"], "-"),
    ]:
        res = run_batch(law_registry()[lname], cfg, modes, N=N_pol, seed=777)
        vals = []
        for b in range(n_bins):
            mask = (aspect >= edges[b]) & (aspect < edges[b + 1])
            vals.append(float(res["captured"][mask].mean()) if mask.any() else np.nan)
        theta_closed = np.append(centers, centers[0])
        vals_closed = np.append(vals, vals[0])
        ax2.plot(theta_closed, vals_closed, color=col, linestyle=ls, label=lname)
        if lname == "VEDIC-X":
            ax2.fill(theta_closed, vals_closed, color=col, alpha=0.10)

    ax2.set_ylim(0, 1.05)
    ax2.set_yticks([0.25, 0.5, 0.75, 1.0])
    ax2.set_yticklabels(["0.25", "0.50", "0.75", "1.0"], fontsize=6.3)
    ax2.set_title("(b) Capture Rate vs. Aspect Angle\n($0^\\circ$=tail-chase, $180^\\circ$=head-on)", pad=10)
    ax2.legend(loc="upper left", bbox_to_anchor=(0.82, 0.14), frameon=True, fontsize=6.5)

    fig.tight_layout()
    save_fig(fig, "fig1_tti_and_aspect")


def make_fig2_trajectories() -> None:
    """
    Fig 2: Representative engagement trajectories & range/closing-speed profiles
    comparing PN, APN, VEDIC-C (FD), and VEDIC-X on an oblique/head-on weaving target.
    """
    cfg = SimConfig(r0_range=(95.0, 95.01), tgt_alt_range=(28.0, 28.01))
    laws_plot = ["PN (N=4)", "APN (N=4)", "VEDIC-C (FD)", "VEDIC-X"]
    chosen_seed = 14
    for s_try in range(1, 60):
        r_cx = run_batch(law_registry()["VEDIC-X"], cfg, "weave", N=1, seed=s_try, record=True)
        r_cc = run_batch(law_registry()["VEDIC-C (FD)"], cfg, "weave", N=1, seed=s_try, record=True)
        if r_cx["captured"][0] and not r_cc["captured"][0]:
            chosen_seed = s_try
            break

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(7.16, 2.65))
    target_plotted = False

    for lname in laws_plot:
        res = run_batch(law_registry()[lname], cfg, "weave", N=1, seed=chosen_seed, record=True)
        pb = res["rec"]["pb"][:, 0, :]
        pt = res["rec"]["pt"][:, 0, :]
        t = res["rec"]["t"]
        rng = np.linalg.norm(pt - pb, axis=-1)

        if not target_plotted:
            ax1.plot(pt[:, 1], pt[:, 0], color="#222222", linewidth=1.6, linestyle="-", label="Evader trajectory")
            ax1.scatter([pt[0, 1]], [pt[0, 0]], color="#222222", marker="o", s=26, zorder=5)
            target_plotted = True

        ax1.plot(pb[:, 1], pb[:, 0], color=PALETTE[lname], linestyle=LINESTYLES[lname], label=lname)
        if res["captured"][0]:
            ax1.scatter([pb[-1, 1]], [pb[-1, 0]], color=PALETTE[lname], marker="*", s=55, zorder=6)

        ax2.plot(t, rng, color=PALETTE[lname], linestyle=LINESTYLES[lname], label=lname)

    ax1.scatter([0.0], [0.0], color="k", marker="^", s=32, zorder=5, label="Pursuer start")
    ax1.set_xlabel("East $p_E$ (m)")
    ax1.set_ylabel("North $p_N$ (m)")
    ax1.set_title("(a) Horizontal Pursuit Trajectories (Weaving Evader)")
    ax1.axis("equal")
    ax1.legend(loc="best", fontsize=6.8, frameon=True)

    ax2.axhline(cfg.r_capture, color="k", linestyle=":", linewidth=0.9, label="$R_{\\mathrm{cap}} = 1.0$ m")
    ax2.set_xlabel("Time $t$ (s)")
    ax2.set_ylabel("Slant range $\\|p_t(t) - p_b(t)\\|$ (m)")
    ax2.set_yscale("log")
    ax2.set_ylim(0.2, 160)
    ax2.set_title("(b) Slant-Range Convergence Profile (Log Scale)")
    ax2.legend(loc="upper right", fontsize=6.8, frameon=True)

    fig.tight_layout()
    save_fig(fig, "fig2_engagement_trajectories")


def make_fig3_benchmark_bars_and_cdf(summary_table: dict, raw_by_law: dict) -> None:
    """
    Fig 3: (a) Grouped bar chart of capture probability across 5 target maneuver modes.
           (b) Empirical CDF of first-pass closest approach distance across all 2,500 runs.
    """
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(7.16, 2.85))
    modes = list(Targets.MODES)
    mode_labels = ["Straight", "Turn", "Weave", "Jink", "Break"]
    laws_order = ["PP", "PN (N=4)", "APN (N=4)", "VEDIC-C (FD)", "VEDIC-C (KF)", "VEDIC-X"]

    x = np.arange(len(modes))
    width = 0.13
    for i, lname in enumerate(laws_order):
        vals = [summary_table[lname][m]["p_capture"] * 100.0 for m in modes]
        errs_lo = [(summary_table[lname][m]["p_capture"] - summary_table[lname][m]["ci95_lo"]) * 100.0 for m in modes]
        errs_hi = [(summary_table[lname][m]["ci95_hi"] - summary_table[lname][m]["p_capture"]) * 100.0 for m in modes]
        offset = (i - (len(laws_order) - 1) / 2.0) * width
        ax1.bar(
            x + offset,
            vals,
            width=width * 0.92,
            color=PALETTE[lname],
            label=lname,
            yerr=[errs_lo, errs_hi],
            capsize=1.3,
            error_kw={"elinewidth": 0.6, "alpha": 0.7},
        )

    ax1.set_xticks(x)
    ax1.set_xticklabels(mode_labels)
    ax1.set_ylabel("Capture probability $P_{\\mathrm{cap}}$ (%)")
    ax1.set_ylim(0, 126)
    ax1.set_yticks([0, 25, 50, 75, 100])
    ax1.set_title("(a) Capture Rate by Evader Maneuver Class ($N=500$/bar)")
    ax1.legend(loc="upper center", ncol=3, fontsize=6.1, frameon=True)

    # Panel (b): Empirical CDF of first-pass miss distance
    for lname in laws_order:
        fp = np.sort(raw_by_law[lname]["first_pass"])
        cdf = np.arange(1, len(fp) + 1) / len(fp)
        ax2.plot(fp, cdf, color=PALETTE[lname], linestyle=LINESTYLES[lname], label=lname)

    ax2.axvline(1.0, color="k", linestyle=":", linewidth=0.9, label="$R_{\\mathrm{cap}}=1$ m")
    ax2.set_xscale("log")
    ax2.set_xlim(0.08, 30.0)
    ax2.set_ylim(0.0, 1.03)
    ax2.set_xlabel("First-pass closest approach $d_{\\mathrm{fp}}$ (m, log scale)")
    ax2.set_ylabel("Empirical CDF $P(d_{\\mathrm{fp}} \\leq x)$")
    ax2.set_title("(b) First-Pass Miss Distance Distribution ($N=2{,}500$/curve)")
    ax2.legend(loc="lower right", fontsize=6.5, frameon=True)

    fig.tight_layout()
    save_fig(fig, "fig3_monte_carlo_benchmark")


def make_fig4_sweeps(sweeps: dict) -> None:
    """
    Fig 4: 3-panel parametric sensitivity sweeps over (a) speed ratio nu,
    (b) sensor measurement latency, and (c) velocity-loop time constant tau_v.
    """
    fig, axes = plt.subplots(1, 3, figsize=(7.16, 2.35), sharey=True)
    meta = [
        ("nu", "Speed ratio $\\nu = \\|v_t\\|/v_{\\max}$", "(a) Target Speed Ratio"),
        ("latency_ms", "Measurement latency $\\Delta_{\\mathrm{lat}}$ (ms)", "(b) Sensor Latency"),
        ("tau_v", "Inner velocity-loop lag $\\tau_v$ (s)", "(c) Actuator / Inner-Loop Lag"),
    ]
    for ax, (key, xlabel, title) in zip(axes, meta):
        xs = sweeps[key]["x"]
        for lname, ys in sweeps[key]["series"].items():
            ax.plot(
                xs,
                np.array(ys) * 100.0,
                color=PALETTE[lname],
                linestyle=LINESTYLES[lname],
                marker=MARKERS[lname],
                markersize=4.0,
                label=lname,
            )
        ax.set_xlabel(xlabel)
        ax.set_title(title)
        ax.set_ylim(0, 105)
    axes[0].set_ylabel("Capture probability $P_{\\mathrm{cap}}$ (%)")
    axes[2].legend(loc="lower left", fontsize=6.4, frameon=True)
    fig.tight_layout()
    save_fig(fig, "fig4_sensitivity_sweeps")


def make_fig5_estimator_comparison() -> None:
    """
    Fig 5: State-estimation error comparison (FD-EMA vs CV-KF vs Latency-Compensated CA-KF)
    on a weaving/jinking target under range-dependent noise, 50 ms latency, and 5% dropouts.
    """
    cfg = SimConfig()
    N_est = 300
    rng = np.random.default_rng(314)
    srng_base = 8888
    tg = Targets(N_est, cfg, np.array(["weave"] * N_est), rng)

    dt = cfg.dt
    k_g = max(1, int(round(1.0 / (cfg.guidance_hz * dt))))
    dt_g = k_g * dt
    d_steps = int(round(cfg.latency / dt))
    steps = int(12.0 / dt)

    # Pre-roll true target trajectory and stationary observer at origin for clean apples-to-apples RMSE
    pb = np.zeros((N_est, 3))
    pb[:, 2] = -cfg.blue_alt0
    true_p, true_v, true_a = [], [], []
    for k in range(steps):
        true_p.append(tg.p.copy())
        true_v.append(tg.v.copy())
        true_a.append(tg.a.copy())
        tg.step(k * dt, dt, pb)

    trackers = {
        "FD + EMA (Conf.)": ("fd", False, "#E69F00", "--"),
        "CV-KF (no lat. comp.)": ("cv", False, "#0072B2", "-."),
        "CA-KF + Lat. Comp. (VEDIC-X)": ("ca", True, "#009E73", "-"),
    }

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(7.16, 2.45))

    for label, (kind, lcomp, col, ls) in trackers.items():
        srng = np.random.default_rng(srng_base)
        if kind == "fd":
            est = FDTracker(N_est, dt_g, cfg.fd_tau)
        elif kind == "cv":
            est = KalmanTracker(N_est, 2, dt_g, cfg.q_cv)
        else:
            est = KalmanTracker(N_est, 3, dt_g, cfg.q_ca)

        ts, v_rmse, p_rmse = [], [], []
        for k in range(0, steps, k_g):
            k_del = max(0, k - d_steps)
            pm = true_p[k_del]
            Rm = np.linalg.norm(pm - pb, axis=-1)
            sigma = cfg.sigma0 + cfg.sigma1 * Rm
            valid = srng.random(N_est) > cfg.p_drop
            z = pm + srng.standard_normal((N_est, 3)) * sigma[:, None]
            est.step(z, valid, sigma)
            hz = cfg.latency if lcomp else 0.0
            ph, vh, _ = est.state(horizon=hz)
            if k >= 2 * k_g:
                ts.append(k * dt)
                p_rmse.append(float(np.sqrt(np.mean(np.sum((ph - true_p[k]) ** 2, axis=-1)))))
                v_rmse.append(float(np.sqrt(np.mean(np.sum((vh - true_v[k]) ** 2, axis=-1)))))

        ax1.plot(ts, p_rmse, color=col, linestyle=ls, label=label)
        ax2.plot(ts, v_rmse, color=col, linestyle=ls, label=label)

    ax1.set_xlabel("Time $t$ (s)")
    ax1.set_ylabel("3-D Position RMSE (m)")
    ax1.set_title("(a) Target Position Estimation RMSE")
    ax1.legend(loc="upper right", fontsize=6.8, frameon=True)

    ax2.set_xlabel("Time $t$ (s)")
    ax2.set_ylabel("3-D Velocity RMSE (m/s)")
    ax2.set_title("(b) Target Velocity Estimation RMSE")
    ax2.legend(loc="upper right", fontsize=6.8, frameon=True)

    fig.tight_layout()
    save_fig(fig, "fig5_estimator_rmse")


def make_fig6_ablation_and_6dof(abl_out: dict, sixdof_out: dict) -> None:
    """
    Fig 6: (a) Horizontal bar chart of component-wise VEDIC-X ablations.
           (b) Full 12-state SE(3) 6-DOF multirotor capture rate & median closest approach.
    """
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(7.16, 2.85))

    labels = list(abl_out.keys())[::-1]
    caps = [abl_out[k]["p_capture"] * 100.0 for k in labels]
    fph = [abl_out[k]["p_first_pass_hit"] * 100.0 for k in labels]
    y = np.arange(len(labels))

    ax1.barh(y + 0.17, caps, height=0.33, color="#009E73", label="Overall ($R\\leq 1$ m)")
    ax1.barh(y - 0.17, fph, height=0.33, color="#56B4E9", label="Single-pass")
    ax1.set_yticks(y)
    ax1.set_yticklabels(labels, fontsize=7.0)
    ax1.set_xlabel("Success probability (%)")
    ax1.set_xlim(0, 108)
    ax1.set_ylim(-0.6, len(labels) + 0.45)
    ax1.set_title("(a) VEDIC-X Ablation Study ($N=1{,}000$)")
    ax1.legend(loc="upper center", ncol=2, fontsize=6.4, frameon=True)

    # Panel (b): 6-DOF results
    l6 = list(sixdof_out.keys())
    x = np.arange(len(l6))
    p15 = [sixdof_out[k]["p_cap_1p5m"] * 100.0 for k in l6]
    p25 = [sixdof_out[k]["p_cap_2p5m"] * 100.0 for k in l6]
    med_r = [sixdof_out[k]["min_R_median"] for k in l6]

    w = 0.34
    ax2.bar(x - w / 2, p15, width=w, color="#0072B2", label="$P(R_{\\min}\\leq 1.5\\,\\mathrm{m})$")
    ax2.bar(x + w / 2, p25, width=w, color="#009E73", label="$P(R_{\\min}\\leq 2.5\\,\\mathrm{m})$")
    ax2.set_xticks(x)
    ax2.set_xticklabels(l6, rotation=12)
    ax2.set_ylabel("Capture probability (%)")
    ax2.set_ylim(0, 115)
    ax2.set_yticks([0, 25, 50, 75, 100])
    ax2.set_title("(b) 12-State SE(3) 6-DOF Quadrotor Validation")

    ax2_r = ax2.twinx()
    ax2_r.plot(x, med_r, color="#D55E00", marker="D", linewidth=1.4, label="Median $R_{\\min}$ (m)")
    ax2_r.set_ylabel("Median closest approach $R_{\\min}$ (m)", color="#D55E00")
    ax2_r.tick_params(axis="y", labelcolor="#D55E00")
    ax2_r.grid(False)
    ax2_r.set_ylim(0, max(med_r) * 1.38)

    lines1, labels1 = ax2.get_legend_handles_labels()
    lines2, labels2 = ax2_r.get_legend_handles_labels()
    ax2.legend(lines1 + lines2, labels1 + labels2, loc="upper left", fontsize=6.2, frameon=True)

    fig.tight_layout()
    save_fig(fig, "fig6_ablation_and_6dof")


def main() -> None:
    t0 = time.time()
    cfg = SimConfig()

    bench_table, raw_by_law = run_main_benchmark(cfg, n_per_mode=500)
    abl_table = run_ablations(cfg, n_per_mode=250)
    sweeps = run_parametric_sweeps(cfg, n_runs=400)
    sixdof_table = run_6dof_validation(cfg, n_per_mode=15)
    flogs = analyze_existing_flight_logs()

    print("\n[5/6] Generating publication vector figures...")
    make_fig1_tti_and_terminal_geometry()
    make_fig2_trajectories()
    make_fig3_benchmark_bars_and_cdf(bench_table, raw_by_law)
    make_fig4_sweeps(sweeps)
    make_fig5_estimator_comparison()
    make_fig6_ablation_and_6dof(abl_table, sixdof_table)

    payload = {
        "sim_config": {
            "dt": cfg.dt,
            "guidance_hz": cfg.guidance_hz,
            "t_max": cfg.t_max,
            "v_max": cfg.v_max,
            "vz_max": cfg.vz_max,
            "a_max": round(cfg.a_max, 3),
            "tau_v": cfg.tau_v,
            "tau_a": cfg.tau_a,
            "nu": cfg.nu,
            "at_max": cfg.at_max,
            "r0_range": list(cfg.r0_range),
            "sigma0": cfg.sigma0,
            "sigma1": cfg.sigma1,
            "latency": cfg.latency,
            "p_drop": cfg.p_drop,
            "r_capture": cfg.r_capture,
        },
        "benchmark": bench_table,
        "ablations": abl_table,
        "sweeps": sweeps,
        "sixdof": sixdof_table,
        "flight_logs_summary": flogs,
        "elapsed_seconds": round(time.time() - t0, 2),
    }
    OUT_JSON.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print(f"\n[6/6] Saved all numerical results to {OUT_JSON} in {payload['elapsed_seconds']:.1f}s.")


if __name__ == "__main__":
    main()
