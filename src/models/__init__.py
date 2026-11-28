"""
Shared Base Models Package (`src.models`).

Provides the common abstractions from which all drones, targets, sensors,
state estimators, and VEDIC / VEDIC-X controllers derive.
"""

from .drone_base import BaseAerialVehicle, BasePursuerDrone, BaseTargetDrone
from .guidance_base import (
    EPS,
    GRAVITY,
    BaseInterceptConfig,
    BaseInterceptController,
    BaseSensor,
    BaseStateEstimator,
)

__all__ = [
    "EPS",
    "GRAVITY",
    "BaseAerialVehicle",
    "BasePursuerDrone",
    "BaseTargetDrone",
    "BaseInterceptConfig",
    "BaseInterceptController",
    "BaseSensor",
    "BaseStateEstimator",
]
