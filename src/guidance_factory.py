"""
Unified Factory for VEDIC vs. VEDIC-X Controllers, Sensors, and Drone Plants.

Allows any simulation runner (`main.py`, `visual_sim.py`, `visual_sim_3d.py`,
or custom scripts) to instantiate or hot-swap between:
  - `'vedic'`   : Original IEEE SPACE 2026 conference controller (`src.vedic`)
  - `'vedic_x'` : Extended IEEE T-AES journal controller (`src.vedic_x`)
and between:
  - `'3dof'`    : `DroneDynamics` (`BasePursuerDrone`)
  - `'6dof'`    : `DroneDynamics6DOF` (`BasePursuerDrone`)
"""

from __future__ import annotations

import numpy as np

from .dynamics import DroneDynamics, DroneDynamics6DOF
from .engine_config import DroneConfig
from .models import BaseInterceptController, BasePursuerDrone
from .sensors import OmniSensor
from .vedic import VEDICConfig, VEDICController
from .vedic_x import VEDICXConfig, VEDICXController

ALGORITHMS = ("vedic", "vedic_x")
DYNAMICS_MODES = ("3dof", "6dof")


def normalize_algorithm_name(name: str | None) -> str:
    if not name:
        return "vedic_x"
    norm = name.strip().lower().replace("-", "_")
    if norm in ("vedic", "vedic_c", "space2026"):
        return "vedic"
    if norm in ("vedic_x", "vedicx", "taes"):
        return "vedic_x"
    raise ValueError(f"Unknown algorithm '{name}'. Expected one of {ALGORITHMS}.")


def create_guidance_controller(
    algorithm: str = "vedic_x",
    drone_cfg: DroneConfig | None = None,
    overrides: dict | None = None,
) -> BaseInterceptController:
    """Instantiate either `VEDICController` or `VEDICXController` from common config."""
    algo = normalize_algorithm_name(algorithm)
    cls_cfg = VEDICConfig if algo == "vedic" else VEDICXConfig
    cls_ctrl = VEDICController if algo == "vedic" else VEDICXController

    if drone_cfg is not None:
        cfg = cls_cfg.from_drone_config(drone_cfg)
    else:
        cfg = cls_cfg()

    if overrides:
        merged = cfg.to_dict()
        for k, v in overrides.items():
            if k in merged and v is not None:
                merged[k] = v
        cfg = cls_cfg.from_dict(merged)

    return cls_ctrl(config=cfg)


def create_sensor(
    algorithm: str = "vedic_x",
    controller: BaseInterceptController | None = None,
    overrides: dict | None = None,
) -> OmniSensor:
    """Create the shared `OmniSensor` matched to the selected guidance configuration."""
    algo = normalize_algorithm_name(algorithm)
    ov = overrides or {}
    cfg = controller.cfg if controller is not None else None

    if algo == "vedic_x":
        latency = ov.get("sensor_latency", getattr(cfg, "sensor_latency", 0.0))
        sigma_0 = ov.get("sigma_0", getattr(cfg, "sigma_0", 0.30))
        sigma_scale = ov.get("sigma_range_scale", getattr(cfg, "sigma_range_scale", 0.01))
        dropout = ov.get("dropout_prob", None)
        return OmniSensor(
            config=cfg,
            latency=latency,
            dropout_prob=dropout,
            sigma_0=sigma_0,
            sigma_range_scale=sigma_scale,
        )
    return OmniSensor(config=cfg)


def create_pursuer_drone(
    dynamics_mode: str = "3dof",
    initial_pos: np.ndarray | list | None = None,
    initial_yaw: float = 0.0,
    drone_cfg: DroneConfig | None = None,
    max_speed: float | None = None,
    max_climb_rate: float | None = None,
    response_time: float = 0.10,
) -> BasePursuerDrone:
    """Create a 3-DOF or 12-state 6-DOF pursuer sharing `BasePursuerDrone`."""
    mode = dynamics_mode.strip().lower()
    init_p = np.asarray(initial_pos if initial_pos is not None else [0.0, 0.0, 0.0], dtype=float)

    if mode == "6dof":
        cfg = drone_cfg or DroneConfig.default_blue()
        if max_speed is not None:
            cfg.max_speed = float(max_speed)
        if max_climb_rate is not None:
            cfg.max_climb_rate = float(max_climb_rate)
        return DroneDynamics6DOF(config=cfg, initial_pos=init_p, initial_yaw=initial_yaw)

    if mode == "3dof":
        return DroneDynamics(
            initial_pos=init_p,
            initial_yaw=initial_yaw,
            max_speed=max_speed if max_speed is not None else 20.0,
            max_climb_rate=max_climb_rate if max_climb_rate is not None else 8.0,
            response_time=response_time,
        )

    raise ValueError(f"Unknown dynamics_mode '{dynamics_mode}'. Expected '3dof' or '6dof'.")
