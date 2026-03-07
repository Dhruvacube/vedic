"""
VEDIC — Velocity-driven Exponential Domain Intercept Controller.

A novel centralized intercept algorithm for autonomous drone dogfight
in GPS-denied environments.

Public API:
    from src.vedic import VEDICController, VEDICConfig, OmniSensor
"""

from .config import VEDICConfig
from .core import VEDICController
from .sensor import OmniSensor

__all__ = ['VEDICConfig', 'VEDICController', 'OmniSensor']
