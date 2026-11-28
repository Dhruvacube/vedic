"""
Common Guidance, Estimation, and Sensing Base Abstractions.

Defines the shared contracts from which BOTH VEDIC (IEEE SPACE 2026) and
VEDIC-X (IEEE T-AES) derive:

  - BaseSensor              : Common 3-D relative target sensor interface
  - BaseStateEstimator      : Common target motion estimator (FD-EMA, CV-KF, CA-KF)
  - BaseInterceptConfig     : Common airframe, altitude, sensor, and engagement settings
  - BaseInterceptController : Shared FSM mission-phase handler (idle/takeoff/search/rtl),
                              altitude-floor law, energy-ratio telemetry, and standardized
                              inertial velocity command output dictionary.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import asdict, dataclass
import json
from pathlib import Path
import numpy as np

GRAVITY = 9.81
EPS = 1e-6


@dataclass
class BaseInterceptConfig:
    """
    Shared configuration fields common to all VEDIC-family controllers.
    """

    # ── Airframe velocity envelope ──
    max_speed: float = 20.0            # m/s — max speed norm / horizontal ceiling
    max_climb_rate: float = 8.0        # m/s — max vertical climb/descent speed
    pursuit_speed: float = 15.0        # m/s — nominal search/cruise speed
    search_yaw_rate: float = 1.047     # rad/s (~60 deg/s)

    # ── Altitude safety & mission geometry ──
    altitude_gain: float = 2.5         # Proportional altitude-error gain (s^-1)
    min_altitude: float = 5.0          # Minimum safe altitude AGL (m)
    tactical_altitude: float = 20.0    # Nominal search/tactical altitude AGL (m)

    # ── Relative sensor parameters ──
    sensor_range: float = 200.0        # Max detection range (m)
    sensor_noise_pos: float = 2.0      # Base position noise std dev (m)
    sensor_noise_vel: float = 1.0      # Base velocity noise std dev (m/s)

    # ── Capture / intercept threshold ──
    kill_radius: float = 10.0          # Proximity capture trigger radius (m)

    @classmethod
    def from_drone_config(cls, drone_cfg) -> "BaseInterceptConfig":
        """Construct config inheriting airframe speed limits from DroneConfig."""
        return cls(
            max_speed=drone_cfg.max_speed,
            max_climb_rate=drone_cfg.max_climb_rate,
            pursuit_speed=drone_cfg.pursuit_speed,
            search_yaw_rate=drone_cfg.search_yaw_rate,
            tactical_altitude=getattr(drone_cfg, "tactical_altitude", 20.0),
            kill_radius=getattr(drone_cfg, "kill_radius", 10.0),
        )

    @classmethod
    def from_dict(cls, d: dict):
        """Instantiate from dictionary (ignoring unknown keys)."""
        valid = {f.name for f in cls.__dataclass_fields__.values()}
        return cls(**{k: v for k, v in d.items() if k in valid})

    @classmethod
    def from_json(cls, path: str):
        with open(path, "r", encoding="utf-8") as f:
            return cls.from_dict(json.load(f))

    def to_dict(self) -> dict:
        return asdict(self)

    def to_json(self, path: str) -> None:
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        with open(path, "w", encoding="utf-8") as f:
            json.dump(self.to_dict(), f, indent=2)


class BaseSensor(ABC):
    """Abstract base class for onboard relative target sensors."""

    @abstractmethod
    def detect(
        self,
        blue_pos: np.ndarray,
        blue_vel: np.ndarray,
        target_pos: np.ndarray,
        target_vel: np.ndarray,
        dt: float,
    ) -> dict:
        """
        Return dict with keys:
          detected (bool), target_pos (ndarray|None), target_vel (ndarray|None),
          range (float), confidence (float), sigma_pos (float).
        """

    @abstractmethod
    def reset(self) -> None:
        """Clear internal sensor filter / latency buffers."""


class BaseStateEstimator(ABC):
    """
    Abstract base class for 3-D target motion estimators
    (Exponential finite-difference in VEDIC; CV-KF / CA-KF in VEDIC-X).
    """

    @abstractmethod
    def step(
        self,
        pos_meas: np.ndarray | None,
        valid: bool,
        dt: float,
        sigma_pos: float = 1.0,
        vel_meas: np.ndarray | None = None,
    ) -> None:
        """Process one discrete sensor frame (measurement update or dropout coast)."""

    @abstractmethod
    def state(self, horizon: float = 0.0) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """
        Return (pos_est, vel_est, accel_est) in NED, optionally forward-propagated
        by `horizon` seconds to compensate sensor transport latency.
        """

    @abstractmethod
    def reset(self) -> None:
        """Reset internal state and covariance."""


class BaseInterceptController(ABC):
    """
    Template-method base class for VEDIC-family centralized guidance controllers.

    Handles:
      - Non-engagement FSM phases (`idle`, `complete`, `takeoff`, `search`, `rtl`)
      - Altitude-floor vertical velocity command helper
      - Specific mechanical energy ratio telemetry
      - Standardized inertial-frame command dictionary output
    Subclasses (`VEDICController` and `VEDICXController`) implement `_compute_engagement(...)`
    and `reset_algorithm_state()`.
    """

    ALGORITHM_NAME: str = "base"

    def __init__(self, config: BaseInterceptConfig):
        self.cfg = config
        self.intercept_point: np.ndarray | None = None
        self.time_to_intercept: float = float("inf")
        self.energy_ratio: float = 1.0
        self.active_horizon: str = "pursuit"
        self.closure_rate_cmd: float = 0.0

    def compute(
        self,
        blue_pos: np.ndarray,
        blue_vel: np.ndarray,
        blue_yaw: float,
        target_pos: np.ndarray | None,
        target_vel: np.ndarray | None,
        dt: float,
        fsm_state: str = "engage",
        target_detected: bool = True,
        sigma_pos: float | None = None,
        **kwargs,
    ) -> dict:
        """
        Unified OODA Act step called identically across headless, 2-D, and 3-D sims.
        Returns inertial-frame [vx, vy, vz] = [vN, vE, vD] commands and telemetry.
        """
        blue_pos = np.asarray(blue_pos, dtype=float)
        blue_vel = np.asarray(blue_vel, dtype=float)

        result = {
            "vx": 0.0,
            "vy": 0.0,
            "vz": 0.0,
            "yaw_rate": 0.0,
            "mode": "idle",
            "algorithm": self.ALGORITHM_NAME,
            "intercept_point": None,
            "tti": float("inf"),
            "energy_ratio": 1.0,
        }

        # ── Non-engagement FSM states (shared across VEDIC and VEDIC-X) ──
        if fsm_state in ("idle", "complete"):
            return result

        if fsm_state == "takeoff":
            result["vz"] = -3.0  # Climb in NED (negative = up)
            result["mode"] = "takeoff"
            return result

        if fsm_state == "search":
            result["vx"] = float(self.cfg.pursuit_speed * 0.5 * np.cos(blue_yaw))
            result["vy"] = float(self.cfg.pursuit_speed * 0.5 * np.sin(blue_yaw))
            result["vz"] = float(self._altitude_command(blue_pos, -self.cfg.tactical_altitude))
            result["yaw_rate"] = float(self.cfg.search_yaw_rate)
            result["mode"] = "search"
            return result

        if fsm_state == "rtl":
            home_xy = kwargs.get("home_pos", np.zeros(3))
            to_home = np.asarray(home_xy, dtype=float)[:2] - blue_pos[:2]
            dist_h = float(np.linalg.norm(to_home))
            if dist_h > 1.0:
                v_rtl = (to_home / dist_h) * min(self.cfg.pursuit_speed, dist_h)
                result["vx"] = float(v_rtl[0])
                result["vy"] = float(v_rtl[1])
            result["vz"] = float(self._altitude_command(blue_pos, -self.cfg.tactical_altitude))
            result["mode"] = "rtl"
            return result

        # ── Engagement states ('track' / 'engage') delegated to concrete algorithm ──
        return self._compute_engagement(
            blue_pos=blue_pos,
            blue_vel=blue_vel,
            blue_yaw=blue_yaw,
            target_pos=None if target_pos is None else np.asarray(target_pos, dtype=float),
            target_vel=None if target_vel is None else np.asarray(target_vel, dtype=float),
            dt=float(dt),
            fsm_state=fsm_state,
            target_detected=bool(target_detected),
            sigma_pos=sigma_pos,
            base_result=result,
            **kwargs,
        )

    def _altitude_command(self, blue_pos: np.ndarray, desired_d: float) -> float:
        """Compute vertical NED velocity command with hard minimum-altitude floor."""
        min_alt_d = -self.cfg.min_altitude
        if blue_pos[2] > min_alt_d:
            return float(-self.cfg.max_climb_rate)
        alt_err = desired_d - blue_pos[2]
        return float(
            np.clip(
                alt_err * self.cfg.altitude_gain,
                -self.cfg.max_climb_rate,
                self.cfg.max_climb_rate,
            )
        )

    def _update_energy_ratio(
        self,
        blue_pos: np.ndarray,
        blue_vel: np.ndarray,
        target_pos: np.ndarray,
        target_vel: np.ndarray,
    ) -> float:
        """Compute specific mechanical energy ratio E_blue / E_target."""
        blue_speed_sq = float(np.dot(blue_vel, blue_vel))
        target_speed_sq = float(np.dot(target_vel, target_vel))
        e_blue = blue_speed_sq + 2.0 * GRAVITY * max(-float(blue_pos[2]), 0.0)
        e_target = target_speed_sq + 2.0 * GRAVITY * max(-float(target_pos[2]), 0.0)
        self.energy_ratio = e_blue / max(e_target, EPS)
        return self.energy_ratio

    def reset(self) -> None:
        """Reset shared telemetry and concrete subclass state."""
        self.intercept_point = None
        self.time_to_intercept = float("inf")
        self.energy_ratio = 1.0
        self.active_horizon = "pursuit"
        self.closure_rate_cmd = 0.0
        self.reset_algorithm_state()

    @abstractmethod
    def _compute_engagement(
        self,
        blue_pos: np.ndarray,
        blue_vel: np.ndarray,
        blue_yaw: float,
        target_pos: np.ndarray | None,
        target_vel: np.ndarray | None,
        dt: float,
        fsm_state: str,
        target_detected: bool,
        sigma_pos: float | None,
        base_result: dict,
        **kwargs,
    ) -> dict:
        """Compute Track / Engage velocity commands in concrete subclass."""

    @abstractmethod
    def reset_algorithm_state(self) -> None:
        """Reset subclass-specific estimators and internal variables."""

    def get_telemetry(self) -> dict:
        """Return common telemetry snapshot for logging and HUD."""
        return {
            "algorithm": self.ALGORITHM_NAME,
            "energy_ratio": float(self.energy_ratio),
            "active_horizon": self.active_horizon,
            "closure_rate_cmd": float(self.closure_rate_cmd),
            "intercept_point": (
                self.intercept_point.tolist() if self.intercept_point is not None else None
            ),
            "tti": float(self.time_to_intercept),
        }
