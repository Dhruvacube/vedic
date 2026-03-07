<div align="center">

# 🛩️ Autonomous Drone Dogfight Simulation

**A Python-based autonomous aerial engagement simulator implementing a novel APEX (Adaptive Predictive EXponential-convergence) intercept algorithm for fastest-possible drone-vs-drone interception in GPS-denied environments.**

[![Python 3.10+](https://img.shields.io/badge/Python-3.10+-blue.svg)](https://python.org)
[![NumPy](https://img.shields.io/badge/NumPy-scientific-013243.svg)](https://numpy.org)
[![Pygame](https://img.shields.io/badge/Pygame-visual%20sim-green.svg)](https://pygame.org)
[![Matplotlib](https://img.shields.io/badge/Matplotlib-plots-orange.svg)](https://matplotlib.org)
[![OpenGL](https://img.shields.io/badge/PyOpenGL-3D%20sim-blueviolet.svg)](https://pyopengl.sourceforge.net/)

<br>

*Blue Team hunter drone autonomously detects, tracks, and intercepts a maneuvering Red Team target drone using the APEX intercept algorithm, omnidirectional sensor model (GPS-denied), and 6DOF rigid-body dynamics.*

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
| **Observe** | Omnidirectional Sensor | 360-degree radar/lidar model with range-dependent noise — no heading dependency (GPS-denied) |
| **Orient** | Target Motion Estimator | APEX's built-in acceleration and turn-rate estimator for target motion prediction |
| **Decide** | Finite State Machine | 7-state deterministic FSM governs mission phases (Idle -> Takeoff -> Search -> Track -> Engage -> RTL -> Complete) |
| **Act** | APEX Algorithm | Novel predictive pursuit law computes inertial velocity commands toward lead intercept point at maximum speed |

### Key Features

- **APEX Intercept Algorithm** -- novel centralized guidance law: pure pursuit with iterative lead prediction, corridor denial, and energy-state scheduling
- **GPS-Denied Omnidirectional Sensor** -- 360-degree radar/lidar model with range noise, replaces heading-dependent camera
- **6DOF Rigid-Body Dynamics** -- full 12-state quadrotor with thrust, Euler rotation, motor mixing, yaw damping
- **Motor Mixing** -- X-configuration 4-motor mixer mapping body torques + thrust to individual motor thrusts
- **Attitude Controller** -- inner-loop PID for roll/pitch/yaw/altitude (models Pixhawk/ArduPilot chain)
- **Quadratic Aerodynamic Drag** -- `F = 0.5 * rho * Cd * A * v^2`
- **Centralized Engine Config** -- `DroneConfig` dataclass for all parameters with factory methods and JSON serialization
- **3D OpenGL Visualization** -- wireframe quadrotors, ground grid, geofence, 3D trails, kill sphere, orbit camera
- **2D Pygame Visualization** -- top-down engagement view with HUD, trails, FOV cone
- **Flight Logger** -- automatic JSON/CSV telemetry logging for every simulation run
- **Monocular range estimation** from bounding box size using pinhole camera geometry
- **5 target flight patterns**: figure-8, circle, random walk, straight-line, and aggressive evasive
- **Deterministic FSM** with full traceability — every state transition is logged
- **Safety systems**: geofence, battery monitoring, RTL (Return To Launch)
- **Batch testing** across all flight patterns with aggregate success-rate reporting
- **2D Pygame visualization** (top-down) + **3D OpenGL visualization** (full 3D)
- **Matplotlib post-simulation analysis** with 6-panel plots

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
│  │              DRONE DYNAMICS (6DOF)                   │   │
│  │  Blue: 12-state rigid body with motor mixing         │   │
│  │        [pos, vel, roll, pitch, yaw, p, q, r]         │   │
│  │        Attitude PID → Motor Mixer → Rigid Body       │   │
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

### `src/engine_config.py` — Centralized Drone Configuration ⭐ NEW
Central `DroneConfig` dataclass holding all tunable parameters:
- **Airframe**: mass, arm length, inertia tensor (Ixx, Iyy, Izz)
- **Propulsion**: max thrust per motor, motor time constant, motor count
- **Aerodynamics**: drag coefficient (Cd), frontal area, air density
- **Motor Mixer**: 4×4 mixing matrix for X-config quadrotor
- **Attitude Controller**: roll/pitch/yaw/altitude PID gains and rate limits
- **Guidance, Fuzzy, FSM, Camera**: all parameters from `defaults.py`
- Factory methods: `default_blue()`, `default_red()`, `from_dict()`, `from_json()`

### `src/drone_dynamics_6dof.py` — 6DOF Rigid-Body Dynamics ⭐ NEW
Full 12-state quadrotor model with complete control pipeline:
1. Velocity commands → desired roll/pitch (tilt-to-translate)
2. **Attitude Controller** (PID) → body torques + thrust
3. **Motor Mixer** → individual motor thrusts (4 motors, X-config)
4. **Euler's equations** → angular acceleration
5. **Euler angle kinematics** → attitude integration
6. **Rigid-body translation** → position/velocity with drag

### `src/drone_dynamics.py` — Legacy 3DOF Physics
- **`DroneDynamics`** — Simplified 3DOF point-mass model (used by 2D sim). First-order lag, drag, velocity limits.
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

### `src/visual_simulation.py` — 2D Real-Time Pygame Visualization
Top-down 2D renderer with pan/zoom camera, trail breadcrumbs, FOV cone, kill-radius ring, LOS indicator, HUD overlay, compass rose, intercept flash.

### `src/visual_simulation_3d.py` — 3D OpenGL Visualization ⭐ NEW
Full 3D renderer using PyOpenGL + Pygame:
- **Wireframe quadrotor** models with motor thrust coloring
- **Orbit + chase camera** (mouse drag / scroll / C key toggle)
- **Ground grid** with compass arrows
- **Geofence cylinder** (semi-transparent)
- **3D flight trails** with gradient alpha
- **Kill-radius sphere** and **LOS line**
- **2D HUD overlay** showing 6DOF state (roll, pitch, yaw, thrust, motor thrusts)
- **Intercept flash** (expanding sphere)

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
pip install -r requirements.txt
```

### Dependencies

| Package | Version | Purpose |
|---------|---------|---------|
| `numpy` | ≥ 2.0 | Vector math, linear algebra, Kalman filter |
| `matplotlib` | ≥ 3.8 | Post-simulation 6-panel analysis plots |
| `pygame` | ≥ 2.5 | Real-time 2D simulation + 3D HUD overlay |
| `PyOpenGL` | ≥ 3.1 | 3D OpenGL rendering for 3D visual simulation |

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

### 2D Real-Time Visual Simulation (Pygame)

```bash
python visual_sim.py
python visual_sim.py --pattern circle --no-fuzzy
```

### 3D Real-Time Visual Simulation (OpenGL) ⭐ NEW

Full 3D rendering with 6DOF dynamics, motor mixing, and attitude controller:

```bash
python visual_sim_3d.py
python visual_sim_3d.py --pattern evasive
python visual_sim_3d.py --config my_drone.json   # Custom engine config
```

#### Controls (Both 2D and 3D)

| Key | 2D Sim | 3D Sim |
|-----|--------|--------|
| `SPACE` | Pause / Resume | Pause / Resume |
| `F` | Toggle Fuzzy ↔ PN | Toggle Fuzzy ↔ PN |
| `+` / `-` | Speed up / slow down | Speed up / slow down |
| `R` | Restart | Restart |
| `G` | Toggle grid | Toggle grid |
| `T` | Toggle trails | Toggle trails |
| `Arrow Keys` | Pan camera | — |
| `Mouse Drag` | — | Orbit camera |
| `Scroll` | Zoom | Zoom |
| `C` | — | Toggle chase / orbit camera |
| `ESC` | Quit | Quit |

#### Engine Configuration via JSON

Create a JSON file to override any `DroneConfig` parameter:

```json
{
    "mass": 2.0,
    "max_speed": 25.0,
    "max_thrust_per_motor": 10.0,
    "nav_constant": 5.0,
    "kill_radius": 3.0,
    "attitude_ctrl": {
        "roll_kp": 8.0,
        "pitch_kp": 8.0
    }
}
```

Then: `python visual_sim_3d.py --config my_drone.json`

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

All parameters are centralized in `DroneConfig` (see `src/engine_config.py`).
You can override any parameter via a JSON config file or a Python dict:

```python
from src.engine_config import DroneConfig

# View all configurable parameters
cfg = DroneConfig.default_blue()
print(cfg.summary())

# Override specific parameters
cfg = DroneConfig.from_dict({
    'mass': 2.0,               # kg
    'max_speed': 25.0,         # m/s
    'max_thrust_per_motor': 10.0,  # N
    'drag_coefficient': 0.35,
    'nav_constant': 5.0,
    'kill_radius': 3.0,
    'attitude_ctrl': {'roll_kp': 8.0},
})

# Or load from JSON
cfg = DroneConfig.from_json('my_drone.json')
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
├── main.py                      # Headless simulation (Matplotlib plots)
├── visual_sim.py                # 2D visual simulation entry point
├── visual_sim_3d.py             # 3D visual simulation entry point ⭐ NEW
├── requirements.txt             # Python dependencies
├── src/
│   ├── __init__.py
│   ├── engine_config.py         # Centralized DroneConfig dataclass ⭐ NEW
│   ├── drone_dynamics_6dof.py   # 6DOF rigid-body dynamics ⭐ NEW
│   ├── drone_dynamics.py        # Legacy 3DOF dynamics + Red target
│   ├── simulation.py            # Core simulation engine (OODA loop)
│   ├── fsm.py                   # 7-state Finite State Machine
│   ├── camera_model.py          # Pinhole camera + range estimation
│   ├── kalman_filter.py         # 3D linear Kalman filter
│   ├── guidance.py              # PP, PN, Augmented PN guidance
│   ├── fuzzy_logic.py           # Mamdani fuzzy inference controller
│   ├── visual_servoing.py       # IBVS visual servoing
│   ├── pid_controller.py        # PID with anti-windup
│   ├── defaults.py              # Default constants
│   ├── utils.py                 # Math utilities
│   ├── flight_logger.py         # CSV + JSON flight data logger
│   ├── visual_simulation.py     # 2D Pygame renderer
│   └── visual_simulation_3d.py  # 3D OpenGL renderer ⭐ NEW
├── matlab/                      # MATLAB reference implementation
└── env/                         # Python virtual environment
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
