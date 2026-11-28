#!/usr/bin/env python
"""
2D Real-Time Visual Multirotor Pursuit Simulation — Entry Point.

Supports live hot-swapping between:
  - `vedic`   : Original IEEE SPACE 2026 conference controller (`src.vedic`)
  - `vedic_x` : Extended IEEE T-AES journal controller (`src.vedic_x`, default)

Usage:
    python visual_sim.py [--algo vedic_x|vedic] [--pattern <pattern>] [--fast]
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from src.visual_simulation import VisualDogfightSimulation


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

    algo_label = "VEDIC-X (IEEE T-AES)" if config["algorithm"] == "vedic_x" else "VEDIC (IEEE SPACE 2026)"
    print("=" * 60)
    print("  AUTONOMOUS MULTIROTOR PURSUIT — 2D VISUAL SIMULATION")
    print("=" * 60)
    print(f"  Guidance:  {algo_label}")
    print(f"  Pattern:   {config.get('target_pattern', 'figure8')}")
    print("  Press V or F in-sim to toggle live between VEDIC and VEDIC-X")
    print("=" * 60)

    sim = VisualDogfightSimulation(config)
    sim.run()


if __name__ == "__main__":
    main()
