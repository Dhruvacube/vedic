<div align="center">

# 🛩️ Autonomous Drone Dogfight Simulation

**A Python-based autonomous aerial engagement simulator implementing missile-guidance algorithms, computer vision pipelines, and intelligent decision-making for UAV intercept scenarios.**

[![Python 3.10+](https://img.shields.io/badge/Python-3.10+-blue.svg)](https://python.org)
[![NumPy](https://img.shields.io/badge/NumPy-scientific-013243.svg)](https://numpy.org)
[![Pygame](https://img.shields.io/badge/Pygame-visual%20sim-green.svg)](https://pygame.org)
[![Matplotlib](https://img.shields.io/badge/Matplotlib-plots-orange.svg)](https://matplotlib.org)

<br>

*Blue Team hunter drone autonomously detects, tracks, and intercepts a maneuvering Red Team target drone using Proportional Navigation guidance, Kalman-filtered state estimation, and a visual servoing control loop.*

</div>

---

## 📋 Table of Contents

- [Overview](#overview)
- [System Architecture](#system-architecture)
- [Module Reference](#module-reference)
- [Getting Started](#getting-started)
- [Usage](#usage)
- [Simulation Modes](#simulation-modes)
- [Configuration](#configuration)
- [MATLAB Reference](#matlab-reference)
- [Project Structure](#project-structure)

---

## Overview

This project implements a complete technical proof-of-concept for an **autonomous drone-vs-drone engagement system**. A "Blue Team" defender drone must autonomously detect, pursue, and intercept a maneuvering "Red Team" target drone — all without human-in-the-loop control.

The simulation models the full **OODA loop** (Observe → Orient → Decide → Act) at each time step:

| Phase | Subsystem | Description |
|-------|-----------|-------------|
| **Observe** | Camera Model | Pinhole camera projects 3D targets onto a 2D image plane with noise and FOV constraints |
| **Orient** | Kalman Filter | 3D linear Kalman filter fuses noisy detections into smooth state estimates; coasts during occlusions |
| **Decide** | Finite State Machine | 7-state deterministic FSM governs mission phases (Idle → Takeoff → Search → Track → Engage → RTL → Complete) |
| **Act** | Guidance + Control | Proportional Navigation computes lead-angle intercepts; IBVS visual servoing keeps the target centered; PID controllers drive actuators |

### Key Features

- **Proportional Navigation (PN)** guidance — the same algorithm used in real missile seekers, adapted for UAV pursuit (`a_cmd = N · V_c · λ̇`)
- **Augmented PN** variant with target-acceleration compensation for maneuvering targets
- **Fuzzy Logic controller** — Mamdani-type inference system with triangular/trapezoidal membership functions as an alternative to PN guidance
- **3D Kalman Filter** for target state estimation with constant-velocity model and measurement coasting
- **Image-Based Visual Servoing (IBVS)** — "Look-and-Move" architecture with decoupled PID on yaw, altitude, and range axes
- **Monocular range estimation** from bounding box size using pinhole camera geometry
- **5 target flight patterns**: figure-8, circle, random walk, straight-line, and aggressive evasive
- **Deterministic FSM** with full traceability — every state transition is logged
- **Safety systems**: geofence boundary enforcement, battery monitoring, RTL (Return To Launch)
- **Batch testing** across all flight patterns with aggregate success-rate reporting
- **Real-time Pygame visualization** with HUD, flight trails, FOV cone, kill-radius ring, and intercept flash effects
- **Matplotlib post-simulation analysis** with 6-panel plots (3D trajectory, top-down view, range profile, FSM timeline, control commands, altitude profile)

---

## System Architecture

```
┌─────────────────────────────────────────────────────────────┐
│                    SIMULATION LOOP (20 Hz)                  │
│                                                             │
│  ┌─────────┐    ┌─────────┐    ┌─────────┐    ┌─────────┐  │
│  │ OBSERVE │───▶│ ORIENT  │───▶│ DECIDE  │───▶│   ACT   │  │
│  │         │    │         │    │         │    │         │  │
│  │ Camera  │    │ Kalman  │    │  FSM    │    │PN / APN │  │
│  │ Model   │    │ Filter  │    │         │    │ Fuzzy   │  │
│  │ (pinhole│    │ (3D,    │    │ 7-state │    │ IBVS    │  │
│  │  + noise│    │  const- │    │ determ- │    │ PID     │  │
│  │  + FOV) │    │  vel)   │    │ inistic │    │         │  │
│  └─────────┘    └─────────┘    └─────────┘    └─────────┘  │
│       │                                            │        │
│       ▼                                            ▼        │
│  ┌──────────────────────────────────────────────────────┐   │
│  │              DRONE DYNAMICS (3DOF)                   │   │
│  │  Blue: velocity-controlled, first-order lag          │   │
│  │  Red:  autonomous patterns (fig8/circle/random/...)  │   │
│  └──────────────────────────────────────────────────────┘   │
└─────────────────────────────────────────────────────────────┘
```

### FSM State Diagram

```
IDLE ──arm──▶ TAKEOFF ──alt_reached──▶ SEARCH ──target_detected──▶ TRACK
                                         ▲          │                  │
                                         │     target_lost             │
                                         └──────────┘           in_kill_range
                                                                       │
                                                                       ▼
                                    COMPLETE ◀──engage_done──── ENGAGE
                                                                       │
                                         RTL ◀──geofence/battery───────┘
```

---

## Module Reference

### `src/simulation.py` — Core Simulation Engine
The main loop that integrates all subsystems. Runs the OODA cycle at 20 Hz, records telemetry data, and checks intercept conditions. Entry class: `DogfightSimulation`.

### `src/drone_dynamics.py` — Drone Physics
- **`DroneDynamics`** — Simplified 3DOF point-mass model for the Blue hunter drone. Responds to body-frame velocity commands `[vx, vy, vz]` and yaw-rate commands. Models first-order lag (Pixhawk response time), drag, and velocity limits.
- **`TargetDrone`** — Red team adversary with 5 pre-programmed flight patterns: `figure8`, `circle`, `random`, `straight`, `evasive`.

### `src/fsm.py` — Finite State Machine
Deterministic FSM with 7 states (`IDLE`, `TAKEOFF`, `SEARCH`, `TRACK`, `ENGAGE`, `RTL`, `COMPLETE`) and event-driven transitions. Includes safety checks for geofence breach and battery level. Every transition is logged for post-mission analysis.

### `src/camera_model.py` — Monocular Camera Simulation
Pinhole camera model that converts 3D world positions to 2D image coordinates. Simulates:
- Field-of-view constraints (70° horizontal default)
- Detection probability (95% per frame)
- Pixel noise (Gaussian, σ = 3px)
- **Monocular range estimation**: `R = f · W_physical / W_pixels`
- Maximum detection range (300m)
- Minimum bounding-box size for detection (4px)

### `src/kalman_filter.py` — 3D Kalman Filter
Linear Kalman filter tracking position and velocity in NED frame:
- **State**: `[x, y, z, vx, vy, vz]` (6-state)
- **Measurement**: `[x, y, z]` (position from vision pipeline)
- **Model**: Constant-velocity prediction
- **Coasting**: Propagates state estimate for up to 3 seconds without measurements
- Joseph-form covariance update for numerical stability

### `src/guidance.py` — Guidance Laws
Three intercept guidance algorithms:
| Algorithm | Equation | Use Case |
|-----------|----------|----------|
| **Pure Pursuit** | Velocity vector → target | Fallback when LOS rate is unreliable |
| **Proportional Navigation (PN)** | `a = N · V_c · λ̇` | Primary pursuit law, N = 3–5 |
| **Augmented PN** | PN + `(N/2) · a_target⊥` | Maneuvering targets (acceleration compensation) |

### `src/fuzzy_logic.py` — Fuzzy Logic Controller
Mamdani-type fuzzy inference system for defender guidance:
- **Inputs**: range-to-target, closing rate, bearing error
- **Outputs**: speed command, turn-rate command
- Triangular and trapezoidal membership functions
- Centroid defuzzification
- Human-interpretable rule base (alternative to PN)

### `src/visual_servoing.py` — IBVS Controller
Image-Based Visual Servoing using "Look-and-Move" architecture:
- `err_x` (horizontal pixel error) → yaw rate via PID
- `err_y` (vertical pixel error) → altitude velocity via PID
- `range_est` (bounding box size) → forward velocity (range-scaled)
- Off-center speed reduction to prioritize centering before closing

### `src/pid_controller.py` — PID Controllers
Discrete PID with anti-windup (integral clamping) and derivative low-pass filtering. `PIDControllerSet` bundles yaw, altitude, and forward-velocity channels with tuned gains.

### `src/utils.py` — Math Utilities
Rotation matrices (X, Y, Z, full Euler ZYX), body↔inertial frame transforms, LOS angle/elevation computation, closing velocity, LOS rate (`λ̇`), angle wrapping, and clamping.

### `src/visual_simulation.py` — Real-Time Pygame Visualization
676-line Pygame renderer featuring:
- Top-down 2D engagement view with pan/zoom camera
- Flight trail breadcrumbs (color-coded by FSM state)
- Camera FOV cone visualization
- Kill-radius ring around Blue drone
- Line-of-sight indicator (color-coded by range)
- HUD overlay (state, range, altitude, guidance mode, sim time)
- Compass rose
- Intercept burst flash effect
- Fuzzy Logic / PN guidance toggle (press `F` in-sim)

---

## Getting Started

### Prerequisites

- **Python 3.10+**
- pip (Python package manager)

### Installation

```bash
# Clone the repository
git clone <repository-url>
cd "drone dogfight"

# Create a virtual environment (recommended)
python -m venv env

# Activate virtual environment
# Windows:
env\Scripts\activate
# Linux/Mac:
source env/bin/activate

# Install dependencies
pip install numpy matplotlib pygame
```

### Dependencies

| Package | Version | Purpose |
|---------|---------|---------|
| `numpy` | ≥ 1.24 | Vector math, linear algebra, Kalman filter |
| `matplotlib` | ≥ 3.7 | Post-simulation 6-panel analysis plots |
| `pygame` | ≥ 2.5 | Real-time visual simulation |

---

## Usage

### Headless Simulation (Matplotlib Analysis)

Run the simulation and generate a 6-panel analysis plot:

```bash
python main.py
```

This will simulate a Blue vs Red engagement with default parameters and display:
1. 3D trajectory plot
2. Top-down 2D engagement view (color-coded by FSM state)
3. Range vs Time profile
4. FSM state timeline
5. Control command history
6. Altitude profile

#### Command-Line Options

```bash
python main.py --pattern evasive       # Target flight pattern
python main.py --speed 10.0            # Target speed (m/s)
python main.py --time 120              # Max simulation time (seconds)
python main.py --nav-constant 5.0      # PN navigation gain N
python main.py --save results.png      # Save plot to file
python main.py --no-plot               # Text-only output
python main.py --batch                 # Run all 5 patterns
```

### Real-Time Visual Simulation (Pygame)

Launch the interactive Pygame visualizer:

```bash
python visual_sim.py
```

#### In-Simulation Controls

| Key | Action |
|-----|--------|
| `SPACE` | Pause / Resume |
| `F` | Toggle Fuzzy Logic ↔ PN guidance |
| `+` / `-` | Speed up / slow down simulation |
| `R` | Restart simulation |
| `G` | Toggle grid |
| `T` | Toggle flight trails |
| `Arrow Keys` | Pan camera |
| `Mouse Wheel` | Zoom in / out |
| `ESC` | Quit |

#### Visual Sim Options

```bash
python visual_sim.py --pattern circle   # Target pattern
python visual_sim.py --no-fuzzy         # Start with PN guidance
python visual_sim.py --fast             # Fast target (10 m/s)
```

### Batch Testing

Run all 5 target patterns and get aggregate intercept statistics:

```bash
python main.py --batch
```

Example output:
```
Pattern      Result     Time       Min Range
──────────────────────────────────────────
figure8      HIT        23.5s      2.18m
circle       HIT        18.2s      1.95m
random       HIT        31.4s      3.02m
straight     HIT        15.8s      1.44m
evasive      HIT        42.1s      4.31m

Intercept Success Rate: 100%
```

---

## Simulation Modes

### Target Flight Patterns

| Pattern | Description | Difficulty |
|---------|-------------|------------|
| `figure8` | Figure-8 lemniscate pattern (default test case) | ⭐⭐ |
| `circle` | Circular orbit at constant radius | ⭐ |
| `straight` | Straight-line constant-heading flight | ⭐ |
| `random` | Random walk with periodic direction changes | ⭐⭐⭐ |
| `evasive` | Aggressive rapid direction changes | ⭐⭐⭐⭐ |

### Guidance Modes

| Mode | Description | Toggle |
|------|-------------|--------|
| **Proportional Navigation** | Missile-guidance algorithm: steer to null LOS rate. Optimal for constant-velocity targets. | Default |
| **Fuzzy Logic** | Human-interpretable rule base mapping range, closing rate, and bearing error to speed + turn commands. | Press `F` in visual sim |

---

## Configuration

All simulation parameters are configurable via the `config` dictionary passed to `DogfightSimulation` or `VisualDogfightSimulation`:

```python
config = {
    # Timing
    'dt': 0.05,               # Time step (seconds) — 20 Hz loop
    'max_time': 120.0,         # Maximum simulation duration (seconds)

    # Blue Team (Hunter)
    'blue_start': [0, 0, 0],   # Start position [N, E, D] in meters (NED)
    'blue_max_speed': 15.0,    # Max horizontal speed (m/s)

    # Red Team (Target)
    'red_start': [80, 30, -20],# Start position [N, E, D]
    'target_pattern': 'figure8',# Flight pattern
    'red_speed': 6.0,          # Target speed (m/s)
    'pattern_radius': 40.0,    # Maneuver radius (m)
    'target_altitude': 20.0,   # Flight altitude AGL (m)

    # Guidance
    'nav_constant': 4.0,       # PN gain N (typical: 3–5)
    'pursuit_speed': 12.0,     # Base forward speed (m/s)
    'use_fuzzy': True,         # Enable fuzzy logic controller (visual sim)

    # Camera
    'target_width': 1.0,       # Known target physical width (m)
}
```

### Key Parameters

| Parameter | Default | Impact |
|-----------|---------|--------|
| `nav_constant` (N) | 4.0 | Higher → more aggressive lead-angle steering. 3–5 typical for UAVs. |
| `blue_max_speed` | 15.0 m/s | Must exceed `red_speed` for intercept to be geometrically possible. |
| `red_speed` | 6.0 m/s | Higher values make intercept harder, especially with evasive patterns. |
| `dt` | 0.05s | Simulation time step. 20 Hz matches typical Pixhawk outer-loop rate. |

---

## MATLAB Reference

The `matlab/` directory contains an equivalent MATLAB/Simulink implementation used during early prototyping:

| File | Description |
|------|-------------|
| `run_dogfight.m` | Main simulation script (equivalent to `main.py`) |
| `KalmanFilter3D.m` | Kalman filter class |
| `PIDController.m` | PID controller class |
| `proportional_navigation.m` | PN guidance law |
| `camera_detect.m` | Camera detection simulation |
| `target_update.m` | Target drone dynamics |
| `body_to_inertial.m` | Frame transform |
| `inertial_to_body.m` | Frame transform |
| `rotation_matrix_z.m` | Yaw rotation matrix |
| `wrap_angle.m` | Angle wrapping utility |

---

## Project Structure

```
drone dogfight/
├── main.py                  # Headless simulation entry point (Matplotlib)
├── visual_sim.py            # Real-time visual simulation entry point (Pygame)
├── results.png              # Sample output plot
├── src/
│   ├── __init__.py
│   ├── simulation.py        # Core simulation engine (OODA loop)
│   ├── drone_dynamics.py    # Blue drone physics + Red target patterns
│   ├── fsm.py               # 7-state Finite State Machine
│   ├── camera_model.py      # Pinhole camera + range estimation
│   ├── kalman_filter.py     # 3D linear Kalman filter
│   ├── guidance.py          # PP, PN, Augmented PN guidance
│   ├── fuzzy_logic.py       # Mamdani fuzzy inference controller
│   ├── visual_servoing.py   # IBVS (image-based visual servoing)
│   ├── pid_controller.py    # PID with anti-windup + derivative filter
│   ├── utils.py             # Math utilities (transforms, LOS, etc.)
│   └── visual_simulation.py # Pygame real-time renderer (676 lines)
├── matlab/                  # MATLAB reference implementation
│   ├── run_dogfight.m
│   ├── KalmanFilter3D.m
│   ├── PIDController.m
│   ├── proportional_navigation.m
│   └── ...
└── env/                     # Python virtual environment
```

---

## Technical References

This project is based on the research document:
> **"Autonomous Aerial Engagement Systems: Technical Proof of Concept and Architectural Analysis"**

Key referenced sections:
- **§ 2.1** — System loop rate and timing architecture
- **§ 3.1.1** — Pinhole camera model and monocular range estimation
- **§ 3.3** — Kalman filter design and coasting behavior
- **§ 4.1.1** — Pure Pursuit guidance
- **§ 4.1.2** — Proportional Navigation guidance law
- **§ 4.2** — Image-Based Visual Servoing (IBVS)
- **§ 4.3** — PID controller tuning
- **§ 5.1** — FSM design and traceability
- **§ 5.2** — State definitions and transitions
- **§ 8.1** — Batch scenario testing and validation
- **§ 8.2** — Safety systems (geofencing, battery monitoring)

---

<div align="center">

**Built for research and simulation purposes only.**

</div>
