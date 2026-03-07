"""
VEDIC Algorithm Parameters — Centralized Configuration.

VEDIC: Velocity-driven Exponential Domain Intercept Controller.
A novel intercept guidance law for autonomous drone dogfight
in GPS-denied environments.

All tunable parameters for the VEDIC intercept algorithm live here.
The algorithm reads from this config; simulations pass it in.

Usage:
    from src.vedic import VEDICConfig
    cfg = VEDICConfig()              # defaults
    cfg = VEDICConfig(max_speed=25)  # override
"""

from dataclasses import dataclass, field, asdict
import json
from pathlib import Path


@dataclass
class VEDICConfig:
    """
    Centralized parameter set for the VEDIC intercept algorithm.

    Every tunable knob is here. Change these → algorithm changes.
    Simulations read from this config via the controller.
    """

    # ── Airframe limits ──
    max_speed: float = 20.0            # m/s — max horizontal speed
    max_climb_rate: float = 8.0        # m/s — max vertical speed
    pursuit_speed: float = 15.0        # m/s — base pursuit speed
    search_yaw_rate: float = 1.047     # rad/s (~60 deg/s)

    # ── VEDIC Algorithm Parameters ──
    lead_fraction: float = 0.8         # How much to lead the target (0-1)
    corridor_bias: float = 0.15        # Bias toward target escape route
    accel_smooth_tau: float = 0.3      # Target accel estimator time constant (s)
    turn_rate_smooth_tau: float = 0.4  # Target turn rate estimator tau (s)
    tti_iterations: int = 2            # Iterative TTI refinement steps
    altitude_gain: float = 2.5         # Altitude error → climb rate gain

    # ── Altitude Safety ──
    min_altitude: float = 5.0          # Minimum safe altitude AGL (m)
    tactical_altitude: float = 20.0    # Tactical cruise altitude (m)

    # ── Sensor Parameters ──
    sensor_range: float = 200.0        # Max detection range (m)
    sensor_noise_pos: float = 2.0      # Position noise std dev (m)
    sensor_noise_vel: float = 1.0      # Velocity noise std dev (m/s)

    # ── Engagement ──
    kill_radius: float = 10.0          # Intercept trigger distance (m)

    @classmethod
    def from_drone_config(cls, drone_cfg) -> 'VEDICConfig':
        """Create VEDICConfig from a DroneConfig instance."""
        return cls(
            max_speed=drone_cfg.max_speed,
            max_climb_rate=drone_cfg.max_climb_rate,
            pursuit_speed=drone_cfg.pursuit_speed,
            search_yaw_rate=drone_cfg.search_yaw_rate,
        )

    @classmethod
    def from_dict(cls, d: dict) -> 'VEDICConfig':
        """Create from dict (only known fields)."""
        valid = {f.name for f in cls.__dataclass_fields__.values()}
        return cls(**{k: v for k, v in d.items() if k in valid})

    @classmethod
    def from_json(cls, path: str) -> 'VEDICConfig':
        """Load from JSON file."""
        with open(path) as f:
            return cls.from_dict(json.load(f))

    def to_dict(self) -> dict:
        return asdict(self)

    def to_json(self, path: str):
        """Save to JSON file."""
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        with open(path, 'w') as f:
            json.dump(self.to_dict(), f, indent=2)
