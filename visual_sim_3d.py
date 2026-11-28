#!/usr/bin/env python
"""
3D Real-Time Visual Multirotor Pursuit Simulation (OpenGL + 12-State 6DOF).

Supports live hot-swapping between:
  - `vedic`   : Original IEEE SPACE 2026 conference controller (`src.vedic`)
  - `vedic_x` : Extended IEEE T-AES journal controller (`src.vedic_x`, default)

Usage:
    python visual_sim_3d.py [--algo vedic_x|vedic] [--pattern <pattern>] [--config <json>]
"""

import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from src.engine_config import DroneConfig
from src.visual_simulation_3d import VisualDogfightSimulation3D


def main():
    config = {"algorithm": "vedic_x"}

    if "--algo" in sys.argv:
        idx = sys.argv.index("--algo")
        if idx + 1 < len(sys.argv):
            config["algorithm"] = sys.argv[idx + 1]
    elif "--vedic" in sys.argv or "--no-fuzzy" in sys.argv:
        config["algorithm"] = "vedic"

    if "--pattern" in sys.argv:
        idx = sys.argv.index("--pattern")
        if idx + 1 < len(sys.argv):
            config["target_pattern"] = sys.argv[idx + 1]

    if "--fast" in sys.argv:
        config["red_speed"] = 10.0

    if "--config" in sys.argv:
        idx = sys.argv.index("--config")
        if idx + 1 < len(sys.argv):
            json_path = sys.argv[idx + 1]
            if os.path.isfile(json_path):
                with open(json_path, "r", encoding="utf-8") as f:
                    config["blue_config"] = json.load(f)
                print(f"  Loaded engine config: {json_path}")
            else:
                print(f"  WARNING: Config file not found: {json_path}")

    if "blue_config" in config and isinstance(config["blue_config"], dict):
        blue_cfg = DroneConfig.from_dict(config["blue_config"].copy())
    else:
        blue_cfg = DroneConfig.default_blue()

    algo_label = "VEDIC-X (IEEE T-AES)" if config["algorithm"] == "vedic_x" else "VEDIC (IEEE SPACE 2026)"
    print("=" * 64)
    print("  AUTONOMOUS MULTIROTOR PURSUIT — 3D 6DOF VISUAL SIMULATION")
    print("=" * 64)
    print(f"  Guidance:  {algo_label}")
    print(f"  Pattern:   {config.get('target_pattern', 'figure8')}")
    print("  Dynamics:  12-State SE(3) 6DOF + Motor Mixing + Attitude PID")
    print(f"  T/W Ratio: {blue_cfg.thrust_to_weight:.2f}")
    print(f"  Mass:      {blue_cfg.mass:.2f} kg | Max Speed: {blue_cfg.max_speed:.1f} m/s")
    print("  Press V or F in-sim to toggle live between VEDIC and VEDIC-X")
    print("  Press C to toggle chase / orbit camera")
    print("=" * 64)

    sim = VisualDogfightSimulation3D(config)
    sim.run()


if __name__ == "__main__":
    main()
