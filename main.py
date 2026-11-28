"""
Autonomous Multirotor Pursuit Simulation — CLI Entry Point (`main.py`).

Supports both guidance generations on shared drone & sensor models:
  - `--algo vedic`    : Original IEEE SPACE 2026 conference VEDIC law (`src.vedic`)
  - `--algo vedic_x`  : Extended IEEE T-AES VEDIC-X law (`src.vedic_x`, default)
  - `--dynamics`      : `3dof` (`DroneDynamics`) or `6dof` (`DroneDynamics6DOF`)
  - `--compare`       : Side-by-side benchmark comparing VEDIC vs. VEDIC-X!

Examples:
    python main.py --algo vedic_x --pattern weave
    python main.py --algo vedic --pattern figure8 --no-plot
    python main.py --batch --algo vedic_x --dynamics 6dof
    python main.py --compare --dynamics 6dof
"""

from __future__ import annotations

import argparse
import os
import sys
import numpy as np
import matplotlib

if "--no-plot" in sys.argv or "--batch" in sys.argv or "--compare" in sys.argv:
    matplotlib.use("Agg")
else:
    try:
        matplotlib.use("TkAgg")
    except Exception:
        matplotlib.use("Agg")

import matplotlib.pyplot as plt

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from src.dynamics import TargetDrone
from src.simulation import DogfightSimulation


def plot_results(results: dict, save_path: str | None = None, show: bool = True) -> None:
    """Generate 6-panel engagement analysis plot."""
    log = results["log"]
    time = np.array(log["time"])
    blue_pos = np.array(log["blue_pos"])
    red_pos = np.array(log["red_pos"])
    ranges = np.array(log["range"])
    states = log["state"]
    detections = np.array(log["detection"])
    cmd_vx = np.array(log["cmd_vx"])
    cmd_vz = np.array(log["cmd_vz"])
    cmd_yaw = np.array(log["cmd_yaw_rate"])

    algo_tag = "VEDIC-X (T-AES)" if results.get("algorithm") == "vedic_x" else "VEDIC (SPACE 2026)"
    dyn_tag = str(results.get("dynamics", "3dof")).upper()

    state_colors = {
        "IDLE": "#888888",
        "TAKEOFF": "#FFD700",
        "SEARCH": "#FF8C00",
        "TRACK": "#00BFFF",
        "ENGAGE": "#FF0000",
        "RTL": "#9370DB",
        "COMPLETE": "#32CD32",
    }

    fig = plt.figure(figsize=(20, 16))
    fig.suptitle(
        f"Autonomous Multirotor Pursuit — {algo_tag} [{dyn_tag}]",
        fontsize=16,
        fontweight="bold",
        y=0.98,
    )

    # 1. 3D Trajectory
    ax1 = fig.add_subplot(2, 3, 1, projection="3d")
    ax1.plot(blue_pos[:, 0], blue_pos[:, 1], -blue_pos[:, 2], "b-", lw=1.5, label="Blue (Pursuer)", alpha=0.85)
    ax1.plot(red_pos[:, 0], red_pos[:, 1], -red_pos[:, 2], "r-", lw=1.5, label="Red (Target)", alpha=0.85)
    ax1.scatter(*blue_pos[0, :2], -blue_pos[0, 2], c="blue", s=90, marker="^", zorder=5, label="Blue Start")
    ax1.scatter(*red_pos[0, :2], -red_pos[0, 2], c="red", s=90, marker="v", zorder=5, label="Red Start")
    if results["intercept"]:
        idx = int(np.argmin(ranges))
        ax1.scatter(blue_pos[idx, 0], blue_pos[idx, 1], -blue_pos[idx, 2], c="lime", s=200, marker="*", zorder=10, label="Capture")
    ax1.set_xlabel("North (m)")
    ax1.set_ylabel("East (m)")
    ax1.set_zlabel("Altitude (m)")
    ax1.set_title("3D Engagement Trajectory")
    ax1.legend(fontsize=7, loc="upper right")

    # 2. Top-Down 2D View
    ax2 = fig.add_subplot(2, 3, 2)
    for i in range(1, len(time)):
        color = state_colors.get(states[i], "#888888")
        ax2.plot(blue_pos[i - 1 : i + 1, 1], blue_pos[i - 1 : i + 1, 0], color=color, lw=1.5, alpha=0.75)
    ax2.plot(red_pos[:, 1], red_pos[:, 0], "r-", lw=1.5, alpha=0.65, label="Red (Target)")
    ax2.scatter(blue_pos[0, 1], blue_pos[0, 0], c="blue", s=90, marker="^", zorder=5, label="Blue Start")
    ax2.scatter(red_pos[0, 1], red_pos[0, 0], c="red", s=90, marker="v", zorder=5, label="Red Start")
    if results["intercept"]:
        idx = int(np.argmin(ranges))
        ax2.scatter(blue_pos[idx, 1], blue_pos[idx, 0], c="lime", s=200, marker="*", zorder=10, label="Capture")
    for state_name, color in state_colors.items():
        if state_name in states:
            ax2.plot([], [], color=color, lw=3, label=f"Blue: {state_name}")
    ax2.set_xlabel("East (m)")
    ax2.set_ylabel("North (m)")
    ax2.set_title("Top-Down Engagement View")
    ax2.legend(fontsize=6, loc="upper right")
    ax2.set_aspect("equal")
    ax2.grid(True, alpha=0.3)

    # 3. Range vs Time
    ax3 = fig.add_subplot(2, 3, 3)
    ax3.plot(time, ranges, "k-", lw=1.5, label="Slant Range")
    ax3.axhline(y=10.0, color="r", linestyle="--", alpha=0.7, label="Capture Threshold")
    for state_name in list(dict.fromkeys(states)):
        mask = np.array([s == state_name for s in states])
        if np.any(mask):
            ax3.fill_between(time, 0, ranges.max() * 1.1, where=mask, alpha=0.1, color=state_colors.get(state_name, "#888888"))
    if results["intercept"]:
        ax3.axvline(x=results["intercept_time"], color="g", linestyle=":", alpha=0.8, label=f"Capture (t={results['intercept_time']:.1f}s)")
    ax3.set_xlabel("Time (s)")
    ax3.set_ylabel("Range (m)")
    ax3.set_title("Range to Target")
    ax3.legend(fontsize=7)
    ax3.grid(True, alpha=0.3)
    ax3.set_ylim(bottom=0)

    # 4. FSM Timeline
    ax4 = fig.add_subplot(2, 3, 4)
    state_names = list(state_colors.keys())
    state_indices = {name: i for i, name in enumerate(state_names)}
    state_y = [state_indices.get(s, 0) for s in states]
    for i in range(1, len(time)):
        ax4.barh(state_y[i], time[i] - time[i - 1], left=time[i - 1], height=0.8, color=state_colors.get(states[i], "#888888"), alpha=0.8)
    ax4.set_yticks(range(len(state_names)))
    ax4.set_yticklabels(state_names, fontsize=8)
    ax4.set_xlabel("Time (s)")
    ax4.set_title("FSM State Timeline")
    ax4.grid(True, axis="x", alpha=0.3)
    det_times = time[detections.astype(bool)]
    if len(det_times) > 0:
        ax4.scatter(det_times, [state_indices.get("TRACK", 3)] * len(det_times), c="cyan", s=2, alpha=0.3, label="Detection")

    # 5. Inertial Commands
    ax5 = fig.add_subplot(2, 3, 5)
    ax5.plot(time, cmd_vx, label="vN cmd (m/s)", lw=1, alpha=0.85)
    ax5.plot(time, cmd_vz, label="vD cmd (m/s)", lw=1, alpha=0.85)
    ax5.plot(time, np.degrees(cmd_yaw), label="Yaw Rate (deg/s)", lw=1, alpha=0.85)
    ax5.set_xlabel("Time (s)")
    ax5.set_ylabel("Command Value")
    ax5.set_title("Guidance Commands")
    ax5.legend(fontsize=7)
    ax5.grid(True, alpha=0.3)

    # 6. Altitude Profile
    ax6 = fig.add_subplot(2, 3, 6)
    ax6.plot(time, -blue_pos[:, 2], "b-", lw=1.5, label="Blue Altitude")
    ax6.plot(time, -red_pos[:, 2], "r-", lw=1.5, label="Red Altitude")
    ax6.axhline(y=20.0, color="gray", linestyle="--", alpha=0.5, label="Tactical Alt (20m)")
    ax6.set_xlabel("Time (s)")
    ax6.set_ylabel("Altitude AGL (m)")
    ax6.set_title("Altitude Profile")
    ax6.legend(fontsize=7)
    ax6.grid(True, alpha=0.3)
    ax6.set_ylim(bottom=0)

    plt.tight_layout(rect=[0, 0, 1, 0.96])
    if save_path:
        plt.savefig(save_path, dpi=150, bbox_inches="tight")
        print(f"Figure saved to: {save_path}")
    if show:
        plt.show()
    plt.close(fig)


def run_batch_scenarios(algorithm: str = "vedic_x", dynamics: str = "3dof", speed: float = 6.0) -> list[dict]:
    """Run batch suite for the chosen algorithm and dynamics plant."""
    print("\n" + "=" * 64)
    print(f"BATCH SCENARIO TESTING — {algorithm.upper()} [{dynamics.upper()}]")
    print("=" * 64)

    patterns = ["figure8", "circle", "random", "straight", "evasive"]
    results_summary = []
    for pattern in patterns:
        np.random.seed(42)
        sim = DogfightSimulation(
            {
                "algorithm": algorithm,
                "dynamics": dynamics,
                "target_pattern": pattern,
                "max_time": 90.0,
                "red_speed": speed,
                "blue_max_speed": 20.0,
            }
        )
        result = sim.run(verbose=False)
        results_summary.append(
            {
                "pattern": pattern,
                "intercept": result["intercept"],
                "intercept_time": result["intercept_time"],
                "min_range": result["min_range"],
            }
        )

    print(f"{'Pattern':<12} {'Result':<10} {'Time':<10} {'Min Range':<10}")
    print("-" * 44)
    for r in results_summary:
        status = "HIT" if r["intercept"] else "MISS"
        t_str = f"{r['intercept_time']:.2f}s" if r["intercept_time"] else "N/A"
        print(f"{r['pattern']:<12} {status:<10} {t_str:<10} {r['min_range']:.2f}m")

    rate = sum(1 for r in results_summary if r["intercept"]) / len(results_summary)
    print(f"\nIntercept Success Rate: {rate*100:.0f}%")
    print("=" * 64)
    return results_summary


def run_side_by_side_comparison(dynamics: str = "3dof", speed: float = 10.0) -> None:
    """Compare original VEDIC (SPACE 2026) vs. VEDIC-X (T-AES) on identical seeds."""
    patterns = ["figure8", "circle", "evasive", "weave", "break"]
    print("\n" + "=" * 76)
    print(f"HEAD-TO-HEAD COMPARISON: VEDIC (SPACE 2026) vs. VEDIC-X (T-AES) [{dynamics.upper()}]")
    print("=" * 76)
    print(f"{'Pattern':<10} | {'VEDIC MinR':<12} {'VEDIC Time':<12} | {'VEDIC-X MinR':<14} {'VEDIC-X Time':<12}")
    print("-" * 76)

    for idx, pat in enumerate(patterns):
        row = {}
        for algo in ("vedic", "vedic_x"):
            np.random.seed(100 + idx)
            sim = DogfightSimulation(
                {
                    "algorithm": algo,
                    "dynamics": dynamics,
                    "target_pattern": pat,
                    "max_time": 60.0,
                    "red_speed": speed,
                    "blue_max_speed": 20.0,
                    "kill_radius": 2.5,
                }
            )
            row[algo] = sim.run(verbose=False)

        v_t = f"{row['vedic']['intercept_time']:.2f}s" if row["vedic"]["intercept"] else "MISS"
        vx_t = f"{row['vedic_x']['intercept_time']:.2f}s" if row["vedic_x"]["intercept"] else "MISS"
        print(
            f"{pat:<10} | {row['vedic']['min_range']:>9.2f} m   {v_t:<12} | "
            f"{row['vedic_x']['min_range']:>11.2f} m   {vx_t:<12}"
        )
    print("=" * 76)


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Autonomous Multirotor Pursuit — VEDIC (SPACE 2026) & VEDIC-X (T-AES)"
    )
    parser.add_argument(
        "--algo",
        type=str,
        default="vedic_x",
        choices=["vedic", "vedic_x"],
        help="Guidance algorithm: 'vedic' (SPACE 2026) or 'vedic_x' (T-AES, default)",
    )
    parser.add_argument(
        "--dynamics",
        type=str,
        default="3dof",
        choices=["3dof", "6dof"],
        help="Pursuer drone model: '3dof' (DroneDynamics) or '6dof' (DroneDynamics6DOF)",
    )
    parser.add_argument(
        "--pattern",
        type=str,
        default="figure8",
        choices=list(TargetDrone.PATTERNS),
        help="Target flight pattern (default: figure8)",
    )
    parser.add_argument("--speed", type=float, default=6.0, help="Target speed in m/s (default: 6.0)")
    parser.add_argument("--time", type=float, default=90.0, help="Max simulation time in seconds")
    parser.add_argument("--nav-constant", type=float, default=4.0, help="Legacy PN constant")
    parser.add_argument("--batch", action="store_true", help="Run batch validation across patterns")
    parser.add_argument("--compare", action="store_true", help="Compare VEDIC vs VEDIC-X side-by-side")
    parser.add_argument("--save", type=str, default=None, help="Save plot to file path")
    parser.add_argument("--no-plot", action="store_true", help="Skip interactive plot display")

    args = parser.parse_args()

    if args.compare:
        run_side_by_side_comparison(dynamics=args.dynamics, speed=max(args.speed, 10.0))
        return

    if args.batch:
        run_batch_scenarios(algorithm=args.algo, dynamics=args.dynamics, speed=args.speed)
        return

    sim = DogfightSimulation(
        {
            "algorithm": args.algo,
            "dynamics": args.dynamics,
            "target_pattern": args.pattern,
            "max_time": args.time,
            "red_speed": args.speed,
            "blue_start": [0.0, 0.0, 0.0],
            "red_start": [80.0, 30.0, -20.0],
        }
    )
    results = sim.run(verbose=True)

    if not args.no_plot:
        save_path = args.save or os.path.join(os.path.dirname(os.path.abspath(__file__)), "results.png")
        plot_results(results, save_path=save_path, show=True)
    elif args.save:
        plot_results(results, save_path=args.save, show=False)


if __name__ == "__main__":
    main()
