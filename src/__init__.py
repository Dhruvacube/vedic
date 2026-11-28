"""
Autonomous Multirotor Pursuit & Dogfight Simulation Package (`src`).

Architecture Overview:
  - `src.models`   : Common base classes (`BaseAerialVehicle`, `BasePursuerDrone`,
                     `BaseTargetDrone`, `BaseSensor`, `BaseStateEstimator`,
                     `BaseInterceptConfig`, `BaseInterceptController`)
  - `src.dynamics` : `DroneDynamics` (3-DOF), `DroneDynamics6DOF` (12-state SE(3)),
                     and `TargetDrone` — all derived from `src.models`
  - `src.sensors`  : Shared GNSS-denied `OmniSensor`
  - `src.vedic`    : Original IEEE SPACE 2026 conference VEDIC algorithm
  - `src.vedic_x`  : Extended IEEE T-AES VEDIC-X algorithm (Apollonius-Singer
                     prediction, CA-KF latency compensation, LOS-orthogonal terminal)
"""

from .guidance_factory import (
    ALGORITHMS,
    DYNAMICS_MODES,
    create_guidance_controller,
    create_pursuer_drone,
    create_sensor,
    normalize_algorithm_name,
)

__all__ = [
    "ALGORITHMS",
    "DYNAMICS_MODES",
    "create_guidance_controller",
    "create_pursuer_drone",
    "create_sensor",
    "normalize_algorithm_name",
]
