"""
APEX — Adaptive Predictive EXponential-convergence Intercept Module.

A novel centralized intercept algorithm for autonomous drone dogfight
in GPS-denied environments.

Public API:
    from src.apex import APEXController, APEXConfig, OmniSensor
"""

from .config import APEXConfig
from .core import APEXController
from .sensor import OmniSensor

__all__ = ['APEXConfig', 'APEXController', 'OmniSensor']
