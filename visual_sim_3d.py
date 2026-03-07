#!/usr/bin/env python
"""
3D Visual Drone Dogfight Simulation — Entry Point

Launch a real-time 3D (OpenGL + Pygame) visual simulation of the
Blue (defender, 6DOF) vs Red (target) drone engagement.

Usage:
    python visual_sim_3d.py [--pattern <pattern>] [--no-fuzzy] [--config <json>]

Patterns: figure8, circle, random, straight, evasive

Controls:
    Mouse drag  Orbit camera
    Scroll      Zoom in / out
    C           Toggle chase / orbit camera
    SPACE       Pause / Resume
    F           Toggle Fuzzy Logic / PN guidance
    +/-         Speed up / slow down simulation
    R           Restart
    G           Toggle grid
    T           Toggle trails
    ESC         Quit
"""

import sys
import os
import json

# Ensure project root is importable
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from src.visual_simulation_3d import VisualDogfightSimulation3D
from src.engine_config import DroneConfig


def main():
    config = {}

    if '--no-fuzzy' in sys.argv:
        config['use_fuzzy'] = False

    if '--pattern' in sys.argv:
        idx = sys.argv.index('--pattern')
        if idx + 1 < len(sys.argv):
            config['target_pattern'] = sys.argv[idx + 1]

    if '--fast' in sys.argv:
        config['red_speed'] = 10.0

    # Load DroneConfig overrides from JSON
    if '--config' in sys.argv:
        idx = sys.argv.index('--config')
        if idx + 1 < len(sys.argv):
            json_path = sys.argv[idx + 1]
            if os.path.isfile(json_path):
                with open(json_path, 'r') as f:
                    config['blue_config'] = json.load(f)
                print(f"  Loaded engine config: {json_path}")
            else:
                print(f"  WARNING: Config file not found: {json_path}")

    # Show drone config summary
    if 'blue_config' in config and isinstance(config['blue_config'], dict):
        blue_cfg = DroneConfig.from_dict(config['blue_config'].copy())
    else:
        blue_cfg = DroneConfig.default_blue()

    print("=" * 60)
    print("  AUTONOMOUS DRONE DOGFIGHT — 3D VISUAL SIMULATION")
    print("=" * 60)
    print(f"  Guidance:  {'Fuzzy Logic' if config.get('use_fuzzy', True) else 'Proportional Navigation'}")
    print(f"  Pattern:   {config.get('target_pattern', 'figure8')}")
    print(f"  Dynamics:  6DOF with Motor Mixing + Attitude Controller")
    print(f"  T/W Ratio: {blue_cfg.thrust_to_weight:.2f}")
    print(f"  Mass:      {blue_cfg.mass:.2f} kg")
    print(f"  Max Speed: {blue_cfg.max_speed:.1f} m/s")
    print(f"  Press F in-sim to toggle between Fuzzy and PN")
    print(f"  Press C to toggle chase / orbit camera")
    print("=" * 60)

    sim = VisualDogfightSimulation3D(config)
    sim.run()


if __name__ == '__main__':
    main()
