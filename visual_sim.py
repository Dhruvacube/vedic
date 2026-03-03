#!/usr/bin/env python
"""
Visual Drone Dogfight Simulation — Entry Point

Launch a real-time Pygame visual simulation of the Blue (defender)
vs Red (target) drone engagement with Fuzzy Logic / PN guidance toggle.

Usage:
    python visual_sim.py [--pattern <pattern>] [--no-fuzzy]

Controls:
    SPACE       Pause / Resume
    F           Toggle Fuzzy Logic / PN guidance
    +/-         Speed up / slow down simulation
    R           Restart
    G           Toggle grid
    T           Toggle trails
    Arrow keys  Pan camera
    Mouse wheel Zoom in / out
    ESC         Quit
"""

import sys
import os

# Ensure project root is importable
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from src.visual_simulation import VisualDogfightSimulation


def main():
    # Simple CLI arg parsing
    config = {}

    if '--no-fuzzy' in sys.argv:
        config['use_fuzzy'] = False

    if '--pattern' in sys.argv:
        idx = sys.argv.index('--pattern')
        if idx + 1 < len(sys.argv):
            config['target_pattern'] = sys.argv[idx + 1]

    if '--fast' in sys.argv:
        config['red_speed'] = 10.0

    print("=" * 55)
    print("  AUTONOMOUS DRONE DOGFIGHT — VISUAL SIMULATION")
    print("=" * 55)
    print(f"  Guidance:  {'Fuzzy Logic' if config.get('use_fuzzy', True) else 'Proportional Navigation'}")
    print(f"  Pattern:   {config.get('target_pattern', 'figure8')}")
    print(f"  Press F in-sim to toggle between Fuzzy and PN")
    print("=" * 55)

    sim = VisualDogfightSimulation(config)
    sim.run()


if __name__ == '__main__':
    main()
