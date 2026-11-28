"""
Drone Dynamics Module (`src.dynamics`).

All pursuer and target models inherit from `src.models`:
  - `DroneDynamics`      -> `BasePursuerDrone` (3-DOF outer-loop velocity-lag plant)
  - `DroneDynamics6DOF`  -> `BasePursuerDrone` (12-state SE(3) rigid-body quadrotor)
  - `TargetDrone`        -> `BaseTargetDrone`  (9 scripted & stochastic/reactive patterns)
"""

from ..models.drone_base import BaseAerialVehicle, BasePursuerDrone, BaseTargetDrone
from .simple import DroneDynamics, TargetDrone
from .sixdof import AttitudeController, DroneDynamics6DOF

__all__ = [
    "BaseAerialVehicle",
    "BasePursuerDrone",
    "BaseTargetDrone",
    "DroneDynamics",
    "DroneDynamics6DOF",
    "TargetDrone",
    "AttitudeController",
]
