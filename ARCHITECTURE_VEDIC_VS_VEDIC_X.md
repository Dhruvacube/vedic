# Codebase Architecture: Common Base Models, `VEDIC` vs. `VEDIC-X`

This document maps out the modular package hierarchy unifying the **IEEE SPACE 2026 (`VEDIC`)** and **IEEE T-AES (`VEDIC-X`)** algorithms over shared drone, target, sensor, and estimator base abstractions.

---

## 1. Unified Inheritance Hierarchy (`src/models/`)

Every physical plant, sensor, estimator, and guidance controller in both `VEDIC` and `VEDIC-X` derives from a single shared contract in [`src/models/`](src/models/__init__.py):

```text
src/
├── models/                         # Shared abstract base classes & dataclasses
│   ├── drone_base.py
│   │   ├── BaseAerialVehicle       # NED [pos, vel, yaw], altitude, speed, body-frame transform
│   │   ├── BasePursuerDrone        # Envelope clamping, AGL safety floor, inertial cmd contract
│   │   └── BaseTargetDrone         # Evader kinematics & velocity-derived heading
│   └── guidance_base.py
│       ├── BaseInterceptConfig     # Shared airframe/altitude/sensor/capture dataclass + JSON IO
│       ├── BaseSensor              # Relative 3-D sensor contract: detect() & reset()
│       ├── BaseStateEstimator      # Motion estimator contract: step(), state(horizon), reset()
│       └── BaseInterceptController # Shared FSM phases (idle/takeoff/search/rtl) + compute() API
│
├── dynamics/                       # Concrete drone plants (derived from src.models)
│   ├── simple.py
│   │   ├── DroneDynamics           # -> BasePursuerDrone (3-DOF velocity-lag outer-loop plant)
│   │   └── TargetDrone             # -> BaseTargetDrone  (9 patterns: figure8..evasive + turn/weave/jink/break)
│   └── sixdof.py
│       └── DroneDynamics6DOF       # -> BasePursuerDrone (12-state SE(3) quadrotor + mixer + PID)
│
├── sensors/                        # Shared GNSS-denied 360° sensor (derived from BaseSensor)
│   └── __init__.py -> OmniSensor   # Immediate mode (SPACE 2026) + delayed/dropout mode (T-AES)
│
├── vedic/                          # Original IEEE SPACE 2026 Conference Package
│   ├── config.py                   # VEDICConfig(BaseInterceptConfig)
│   ├── estimator.py                # ExponentialMotionEstimator(BaseStateEstimator)
│   └── core.py                     # VEDICController(BaseInterceptController)
│
├── vedic_x/                        # Extended IEEE T-AES Journal Package (Modular)
│   ├── config.py                   # VEDICXConfig(BaseInterceptConfig)
│   ├── apollonius.py               # Closed-form Apollonius TTI + Singer maneuver displacement
│   ├── estimator.py                # ConstantAccelKalmanEstimator & ConstantVelKalmanEstimator
│   ├── terminal.py                 # Singularity-free LOS-orthogonal parallel terminal law
│   └── core.py                     # VEDICXController(BaseInterceptController)
│
└── guidance_factory.py             # Unified factory: create_guidance_controller / create_pursuer_drone
```

---

## 2. Side-by-Side Comparison: `VEDIC` vs. `VEDIC-X`

| Subsystem | `src.vedic` (IEEE SPACE 2026) | `src.vedic_x` (IEEE T-AES Extended) |
|---|---|---|
| **Base Controller** | `BaseInterceptController` | `BaseInterceptController` *(identical `.compute()` API)* |
| **Target Estimator** | `ExponentialMotionEstimator` (EMA finite differences of velocity & turn rate) | `ConstantAccelKalmanEstimator` (3-state/axis CA-KF, range-scaled variance, dropout coasting, exact $\Delta_{\mathrm{lat}}$ forward propagation) |
| **TTI Calculation** | Heuristic fixed-point iteration (`tti_iterations=2`, `lead_fraction=0.8`) | Exact closed-form Apollonius quadratic root (`apollonius.tti_apollonius`) |
| **Maneuver Lead** | Unbounded quadratic $\frac{1}{2}\hat{a}_t\tau^2$ + horizontal escape bias | Bounded Gauss–Markov Singer kernel $\tau_m^2(e^{-\tau/\tau_m}-1+\tau/\tau_m)\hat{a}_t$ (`apollonius.singer_displacement`) |
| **Terminal Phase** | Full-velocity blend / lateral escape offset (tail-chase oriented) | LOS-orthogonal parallel decomposition (`terminal.los_orthogonal_terminal_velocity`) matching $P_\perp(\hat{r})(\hat{v}_t + \tau_v\hat{a}_t)$ across all $360^\circ$ aspects |
| **Pursuer Plants** | `DroneDynamics` (3-DOF) & `DroneDynamics6DOF` (6-DOF) | Exact same `DroneDynamics` & `DroneDynamics6DOF` (`BasePursuerDrone`) |

---

## 3. Running & Switching Between `VEDIC` and `VEDIC-X`

### Headless CLI & Side-by-Side Comparison (`main.py`)
```bash
# Run extended VEDIC-X (default) or original SPACE 2026 VEDIC
python main.py --algo vedic_x --dynamics 6dof --pattern weave
python main.py --algo vedic   --dynamics 3dof --pattern figure8

# Run batch validation across patterns
python main.py --batch --algo vedic_x --dynamics 6dof

# Head-to-head comparison of VEDIC vs. VEDIC-X on identical seeds
python main.py --compare --dynamics 6dof --speed 10
```

### Real-Time 2-D and 3-D Visual Simulators (`visual_sim.py` & `visual_sim_3d.py`)
```bash
python visual_sim.py --algo vedic_x --pattern weave --fast
python visual_sim_3d.py --algo vedic_x --pattern evasive --fast
```
Press **`V`** (or **`F`**) at any moment inside either visualizer to **hot-swap live** between `VEDIC (SPACE 2026)` and `VEDIC-X (T-AES)` on the exact same flying drone!
