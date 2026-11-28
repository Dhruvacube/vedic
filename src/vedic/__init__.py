"""
VEDIC Package (IEEE SPACE 2026 Conference Baseline).

Implements the original heuristic fixed-point TTI + EMA finite-difference +
escape-corridor bias intercept controller, built on top of `src.models`.

For the extended IEEE T-AES journal version (Apollonius-Singer prediction,
latency-compensated CA-KF, and singularity-free LOS-orthogonal terminal
guidance), see `src.vedic_x`.
"""

from ..sensors import OmniSensor
from .config import VEDICConfig
from .core import VEDICController
from .estimator import ExponentialMotionEstimator

__all__ = [
    "VEDICConfig",
    "VEDICController",
    "ExponentialMotionEstimator",
    "OmniSensor",
]
