"""
VEDIC-X Package (`src.vedic_x` — IEEE T-AES Extended Guidance & Estimation).

Modular components:
  - `VEDICXConfig`                 : Configuration dataclass (extends `BaseInterceptConfig`)
  - `VEDICXController`             : Main controller (extends `BaseInterceptController`)
  - `ConstantAccelKalmanEstimator` : 3-state/axis CA-KF with delay propagation
  - `ConstantVelKalmanEstimator`   : 2-state/axis CV-KF
  - `apollonius`                   : Closed-form Apollonius TTI & Singer displacement
  - `terminal`                     : Singularity-free LOS-orthogonal parallel terminal law
"""

from ..sensors import OmniSensor
from .apollonius import (
    predict_intercept_point,
    singer_displacement,
    tti_apollonius,
    tti_fixed_point,
)
from .config import VEDICXConfig
from .core import VEDICXController
from .estimator import ConstantAccelKalmanEstimator, ConstantVelKalmanEstimator
from .terminal import blend_terminal_velocity, los_orthogonal_terminal_velocity

__all__ = [
    "VEDICXConfig",
    "VEDICXController",
    "ConstantAccelKalmanEstimator",
    "ConstantVelKalmanEstimator",
    "OmniSensor",
    "tti_apollonius",
    "tti_fixed_point",
    "singer_displacement",
    "predict_intercept_point",
    "los_orthogonal_terminal_velocity",
    "blend_terminal_velocity",
]
