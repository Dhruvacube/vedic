<div align="center">

# 🛩️ Autonomous Drone Dogfight Simulation

**A Python-based autonomous aerial engagement simulator implementing a novel VEDIC (Velocity-driven Exponential Domain Intercept Controller) algorithm for fastest-possible drone-vs-drone interception in GPS-denied environments.**

[![Python 3.10+](https://img.shields.io/badge/Python-3.10+-blue.svg)](https://python.org)
[![NumPy](https://img.shields.io/badge/NumPy-scientific-013243.svg)](https://numpy.org)
[![Pygame](https://img.shields.io/badge/Pygame-visual%20sim-green.svg)](https://pygame.org)
[![Matplotlib](https://img.shields.io/badge/Matplotlib-plots-orange.svg)](https://matplotlib.org)
[![OpenGL](https://img.shields.io/badge/PyOpenGL-3D%20sim-blueviolet.svg)](https://pyopengl.sourceforge.net/)

<br>

*Blue Team hunter drone autonomously detects, tracks, and intercepts a maneuvering Red Team target drone using the VEDIC intercept algorithm, omnidirectional sensor model (GPS-denied), and 6DOF rigid-body dynamics.*

</div>

---

## 📋 Table of Contents

- [Overview](#overview)
- [VEDIC Algorithm](#vedic-algorithm)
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
| **Orient** | Target Motion Estimator | VEDIC's built-in acceleration and turn-rate estimator for target motion prediction |
| **Decide** | Finite State Machine | 7-state deterministic FSM governs mission phases (Idle -> Takeoff -> Search -> Track -> Engage -> RTL -> Complete) |
| **Act** | VEDIC Algorithm | Novel predictive pursuit law computes inertial velocity commands toward lead intercept point at maximum speed |

### Key Features

- **VEDIC Intercept Algorithm** -- novel centralized guidance law: pure pursuit with iterative lead prediction, corridor denial, and energy-state scheduling
- **GPS-Denied Omnidirectional Sensor** -- 360-degree radar/lidar model with range noise, replaces heading-dependent camera
- **6DOF Rigid-Body Dynamics** -- full 12-state quadrotor with thrust, Euler rotation, motor mixing, yaw damping
- **Altitude Safety Floor** -- enforces minimum safe altitude (5m AGL) at all times, prevents ground collision
- **Motor Mixing** -- X-configuration 4-motor mixer mapping body torques + thrust to individual motor thrusts
- **Attitude Controller** -- inner-loop PID for roll/pitch/yaw/altitude (models Pixhawk/ArduPilot chain)
- **Quadratic Aerodynamic Drag** -- `F = 0.5 * rho * Cd * A * v^2`
- **Centralized Config** -- `VEDICConfig` dataclass for all algorithm parameters with JSON serialization
- **3D OpenGL Visualization** -- wireframe quadrotors, ground grid, geofence, 3D trails, kill sphere, orbit camera
- **2D Pygame Visualization** -- top-down engagement view with HUD, trails
- **Flight Logger** -- automatic JSON/CSV telemetry logging for every simulation run
- **5 target flight patterns**: figure-8, circle, random walk, straight-line, and aggressive evasive
- **Deterministic FSM** with full traceability — every state transition is logged
- **Safety systems**: geofence, battery monitoring, altitude floor, RTL (Return To Launch)
- **Batch testing** across all flight patterns with aggregate success-rate reporting

---

## VEDIC Algorithm

### Mathematical Formulation

**VEDIC** (Velocity-driven Exponential Domain Intercept Controller) is a novel guidance law designed for autonomous drone intercept in GPS-denied environments. Unlike classical Proportional Navigation (PN) which nulls Line-of-Sight (LOS) rate reactively, VEDIC drives **direct exponential convergence** in range by commanding maximum velocity toward a predicted intercept point.

#### 1. Target Motion Model

The target state is estimated using an exponentially-smoothed acceleration estimator:

```
â_t[k] = (1 - α) · â_t[k-1] + α · (v_t[k] - v_t[k-1]) / Δt
α = min(1, Δt / τ_a)     where τ_a = 0.3s (smoothing time constant)
```

Turn rate is estimated similarly:

```
ω̂_t[k] = (1 - β) · ω̂_t[k-1] + β · Δψ_t / Δt
β = min(1, Δt / τ_ω)     where τ_ω = 0.4s
```

#### 2. Predicted Intercept Point (PIP)

The core innovation: predict WHERE the target will be at time-to-intercept τ:

```
P_intercept = P_target + V_target · τ · λ + ½ · â_t · τ²
```

Where:
- `λ = 0.8` — lead fraction (prevents over-leading)
- `τ = R / V_max` — time-to-go estimate

τ is refined iteratively (2 iterations):

```
τ_{n+1} = 0.5 · τ_n + 0.5 · ||P_intercept - P_blue|| / V_max
```

#### 3. Corridor Denial

When the target is turning (`|ω̂_t| > 0.1 rad/s`), VEDIC biases the intercept point toward the target's escape route:

```
e_escape = [-sin(ψ_t) · sign(ω̂_t),  cos(ψ_t) · sign(ω̂_t),  0]
P_intercept += e_escape · μ · ||V_target|| · τ
```

Where `μ = 0.15` is the corridor denial bias.

#### 4. Velocity Command Law

The fundamental VEDIC command is pure pursuit at maximum speed:

```
d = P_intercept - P_blue
V_cmd = V_max · d / ||d||
```

This gives exponential range convergence:

```
dR/dt ≈ -(V_max - V_target · cos(θ_off))
```

Since `V_max > ||V_target||` by design (interceptor is faster than target), `dR/dt < 0` is guaranteed — **convergence is provable**.

#### 5. Altitude Safety

The vertical command enforces a minimum safe altitude floor:

```
if altitude < h_min:
    v_z = -V_climb_max     (emergency climb)
else:
    v_z = clamp((P_intercept_z - P_blue_z) · K_alt, -V_climb_max, V_climb_max)
```

#### 6. Energy-State Ratio

VEDIC monitors the energy advantage for telemetry and future scheduling:

```
E_blue = ||V_blue||² + 2g · h_blue
E_target = ||V_target||² + 2g · h_target
ε = E_blue / E_target
```

When `ε > 1`, the interceptor has an energy advantage.

### Why Zero Smoothing?

A critical empirical finding: **all velocity smoothing/filtering causes oscillation, not stability.** The 6DOF motor dynamics and attitude PID provide natural first-order lag. Adding explicit smoothing creates a second lag → phase margin drops → limit cycles. VEDIC commands raw velocity vectors and relies on the physical system for damping.

### Why Zero Yaw During Engagement?

The omnidirectional sensor eliminates the need for yaw alignment. Commanding yaw during high-speed pursuit introduces gyroscopic cross-coupling in the 6DOF model (motor torque reaction → roll/pitch perturbation). Setting `yaw_rate = 0` during engagement decouples lateral from rotational dynamics.

### Validation Results

| Pattern | Intercept | Time | Min Range |
|---------|-----------|------|-----------|
| Circle | ✅ Yes | ~7s | 0.1m |
| Figure-8 | ✅ Yes | ~7s | 0.5m |
| Evasive | ✅ Yes | ~20s | 2.7m |
| Straight | ⚠️ Geometry-limited | — | ~88m |

The straight pattern miss is geometric: the target starts 80m away and flies directly away at the same altitude. The interceptor starts on the ground and must take off first, giving the target an insurmountable head start.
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
│  │  Omni   │    │ Internal│    │  FSM    │    │  VEDIC  │  │
│  │ Sensor  │    │ Accel + │    │         │    │Intercept│  │
│  │ (360°,  │    │  Turn   │    │ 7-state │    │  Point  │  │
│  │  GPS-   │    │  Rate   │    │ determ- │    │Corridor │  │
│  │  denied)│    │  Est.   │    │ inistic │    │  Denial │  │
│  └─────────┘    └─────────┘    └─────────┘    └─────────┘  │
│       │                                            │        │
│       ▼                                            ▼        │
│  ┌──────────────────────────────────────────────────────┐   │
│  │      DRONE DYNAMICS (3DOF simple / 6DOF full)        │   │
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

The `matlab/` directory contains an equivalent MATLAB implementation with the VEDIC algorithm:

| File | Description |
|------|-------------|
| `vedic/vedic_config.m` | VEDIC configuration struct (matches Python `VEDICConfig`) |
| `vedic/vedic_compute.m` | Core VEDIC intercept controller |
| `vedic/omni_sensor.m` | Omnidirectional sensor (GPS-denied) |
| `dynamics/simple_dynamics.m` | 3DOF drone dynamics with altitude floor |
| `sim_core.m` | Shared simulation engine (OODA loop) |
| `fsm_update.m` | 7-state Finite State Machine |
| `target_update.m` | Target flight patterns (figure8, circle, evasive, etc.) |
| `run_dogfight.m` | Main entry point |
| `run_terminal.m` | Terminal sim (text + flight logs) |
| `run_2d.m` | 2D top-down visualization |
| `run_3d.m` | 3D full visualization |
| `save_flight_log.m` | Flight log saver (CSV/JSON) |
| `wrap_angle.m` | Angle wrapping utility |

### Running MATLAB Simulations

```matlab
cd matlab

% Terminal simulation
run_dogfight('figure8', 'terminal')
run_dogfight('all', 'terminal')    % Batch test all patterns

% 2D / 3D visualization
run_dogfight('circle', '2d')
run_dogfight('evasive', '3d')
```

---

## Simulink Implementation ⭐ NEW

The `matlab/simulink/` directory contains **two Simulink model versions** of the VEDIC algorithm, both built programmatically and using **Stateflow** for the FSM:

### Version A: MATLAB Function Blocks (`simulink/mfcn/`)

Uses MATLAB Function blocks that wrap the existing `.m` files (`vedic_compute.m`, `omni_sensor.m`, `target_update.m`, `simple_dynamics.m`). Algorithm logic stays in sync with the script-based simulation.

**Build and Run:**

```matlab
cd('matlab/simulink/mfcn')
build_vedic_simulink_mfcn;        % Auto-inits workspace + builds vedic_dogfight_mfcn.slx
sim('vedic_dogfight_mfcn');       % Or press Play in Simulink
```

### Version B: Pure Simulink Blocks (`simulink/pure/`)

Uses **only native Simulink blocks** (Sum, Gain, Product, Sqrt, Saturation, Switch, Discrete Transfer Function, etc.) — no MATLAB Function blocks, no `.m` file dependencies. The entire VEDIC algorithm is visible in the block diagram for researchers to inspect and modify visually.

**Build and Run:**

```matlab
cd('matlab/simulink/pure')
build_vedic_simulink;             % Auto-inits workspace + builds vedic_dogfight.slx
sim('vedic_dogfight');            % Or press Play in Simulink
```

### Changing Target Pattern

```matlab
pattern = 'evasive';              % Set BEFORE calling init
vedic_simulink_init;              % Reloads workspace with new pattern
% Then sim() or press Play
```

Available patterns: `figure8` (default), `circle`, `straight`, `evasive`, `random`

### Simulink Model Architecture

Both models implement the same OODA loop:

```
Clock ──▶ Target Trajectory ──▶ Omni Sensor ──▶ Stateflow FSM
                │                     │               │
                │                     │               ▼
                │                     │         VEDIC Guidance
                │                     │               │
                ▼                     │               ▼
            Intercept ◀──────── Drone Dynamics ◀──────┘
            Detection                 │
                                      ▼
                              Scopes & Logging
```

### Stateflow FSM

The FSM is a Stateflow chart with 6 active states and visual state transitions:

```
Takeoff ──▶ Search ──▶ Track ──▶ Engage
  │           ▲   ◀────┘          │  │
  │           └───────────────────┘  │
  │                                  │
  └──────▶ RTL ──▶ Complete ◀────────┘
          (geofence / battery)
```

### Scopes & Logging

Both models include:
- **Range Scope** — blue↔red range over time
- **Altitude Scope** — blue drone altitude AGL
- **FSM Scope** — state transitions timeline (integer codes 2–7)
- **Velocity Scope** (Version A) — velocity commands [vN, vE, vD]
- **To Workspace** — `sim_range`, `sim_blue_pos`, `sim_red_pos`, `sim_fsm` timeseries
- **Stop Simulation** — auto-stops when range < kill_radius (intercept achieved)

### Simulink File Reference

| File | Description |
|------|-------------|
| `simulink/vedic_simulink_init.m` | Shared workspace initialization (loads `vedic_config()`) |
| `simulink/mfcn/build_vedic_simulink_mfcn.m` | Builds Version A model programmatically |
| `simulink/pure/build_vedic_simulink.m` | Builds Version B model programmatically |
| `simulink/mfcn/vedic_dogfight_mfcn.slx` | Generated Version A model (after build) |
| `simulink/pure/vedic_dogfight.slx` | Generated Version B model (after build) |

### Prerequisites

- MATLAB R2021a or later
- Simulink
- Stateflow

---

## Project Structure

```
drone dogfight/
├── main.py                          # Headless simulation (Matplotlib plots)
├── visual_sim.py                    # 2D visual simulation entry point
├── visual_sim_3d.py                 # 3D visual simulation entry point
├── requirements.txt                 # Python dependencies
├── src/
│   ├── __init__.py
│   ├── vedic/                       # VEDIC algorithm module
│   │   ├── __init__.py
│   │   ├── config.py                #   VEDICConfig dataclass
│   │   ├── core.py                  #   Core intercept controller
│   │   └── sensor.py                #   Omnidirectional sensor
│   ├── dynamics/                    # Drone dynamics
│   │   ├── simple.py                #   3DOF point-mass dynamics
│   │   └── ...
│   ├── engine_config.py             # Centralized DroneConfig dataclass
│   ├── simulation.py                # Core simulation engine (OODA loop)
│   ├── fsm.py                       # 7-state Finite State Machine
│   ├── camera_model.py              # Pinhole camera + range estimation
│   ├── kalman_filter.py             # 3D linear Kalman filter
│   ├── guidance.py                  # PP, PN, Augmented PN guidance
│   ├── fuzzy_logic.py               # Mamdani fuzzy inference controller
│   ├── visual_servoing.py           # IBVS visual servoing
│   ├── defaults.py                  # Default constants
│   ├── utils.py                     # Math utilities
│   ├── flight_logger.py             # CSV + JSON flight data logger
│   ├── visual_simulation.py         # 2D Pygame renderer
│   └── visual_simulation_3d.py      # 3D OpenGL renderer
├── matlab/                          # MATLAB implementation
│   ├── vedic/                       # VEDIC algorithm
│   │   ├── vedic_config.m           #   Config struct
│   │   ├── vedic_compute.m          #   Core intercept controller
│   │   └── omni_sensor.m            #   Omnidirectional sensor
│   ├── dynamics/                    # Drone dynamics
│   │   └── simple_dynamics.m        #   3DOF dynamics with altitude floor
│   ├── simulink/                    # Simulink models ⭐ NEW
│   │   ├── vedic_simulink_init.m    #   Shared workspace initialization
│   │   ├── mfcn/                    #   Version A: MATLAB Function blocks
│   │   │   └── build_vedic_simulink_mfcn.m
│   │   └── pure/                    #   Version B: Pure Simulink blocks
│   │       └── build_vedic_simulink.m
│   ├── sim_core.m                   # Shared simulation engine
│   ├── fsm_update.m                 # FSM function
│   ├── run_dogfight.m               # Main entry point
│   ├── run_terminal.m               # Terminal sim
│   ├── run_2d.m                     # 2D visualization
│   ├── run_3d.m                     # 3D visualization
│   ├── save_flight_log.m            # Flight log saver
│   ├── target_update.m              # Target flight patterns
│   └── wrap_angle.m                 # Angle utility
├── flight_logs/                     # Auto-generated flight logs
└── env/                             # Python virtual environment
```

---

## MATLAB Implementation

The MATLAB implementation mirrors the Python structure with identical VEDIC algorithm:

### Running MATLAB Simulations

```matlab
% Main entry point (add matlab/ to MATLAB path first)
cd matlab

% Terminal simulation (text output + flight logs)
run_dogfight('figure8', 'terminal')
run_dogfight('evasive', 'terminal')
run_dogfight('all', 'terminal')    % Batch test all patterns

% 2D top-down visualization
run_dogfight('circle', '2d')

% 3D full visualization (default)
run_dogfight('figure8')            % Defaults to 3D
run_dogfight('evasive', '3d')

% Or call runners directly
run_terminal('all')                % Batch test
run_2d('figure8')                  % 2D view
run_3d('evasive')                  % 3D view
```

### MATLAB Flight Logs

All MATLAB simulation modes save flight logs to `flight_logs/` in the same format as Python:
- `telemetry.csv` — Per-tick telemetry data
- `events.json` — Intercept and state transition events
- `summary.json` — Mission summary

---

## Technical References

This project is based on the research document:
> **"Autonomous Aerial Engagement Systems: Technical Proof of Concept and Architectural Analysis"**

Key referenced sections:
- **§ 2.1** — System loop rate and timing architecture
- **§ 5.1** — FSM design and traceability
- **§ 5.2** — State definitions and transitions
- **§ 8.1** — Batch scenario testing and validation
- **§ 8.2** — Safety systems (geofencing, battery monitoring)

---

<div align="center">

**Built for research and simulation purposes only.**

</div>
