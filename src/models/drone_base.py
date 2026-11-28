"""
Common Aerial Vehicle & Drone Base Classes.

Defines the shared state and interface hierarchy from which ALL vehicles in
both VEDIC (IEEE SPACE 2026) and VEDIC-X (IEEE T-AES) derive:

    BaseAerialVehicle (ABC)
    ├── BasePursuerDrone (ABC)
    │   ├── DroneDynamics       (3-DOF outer-loop velocity-lag plant)
    │   └── DroneDynamics6DOF   (12-state SE(3) rigid-body quadrotor)
    └── BaseTargetDrone (ABC)
        └── TargetDrone         (Scripted + stochastic/reactive evader)

Frame convention: Inertial North-East-Down (NED), z positive downward,
altitude AGL = -position[2].
"""

from __future__ import annotations

from abc import ABC, abstractmethod
import numpy as np

from ..utils import wrap_angle
from .. import defaults as D


class BaseAerialVehicle(ABC):
    """
    Abstract base class for any 3-D aerial vehicle in NED coordinates.
    """

    def __init__(
        self,
        initial_pos: np.ndarray | list | None = None,
        initial_yaw: float = 0.0,
        default_altitude: float = 20.0,
    ):
        if initial_pos is not None:
            self.position = np.asarray(initial_pos, dtype=float).copy()
        else:
            self.position = np.array([0.0, 0.0, -float(default_altitude)], dtype=float)

        self.velocity = np.zeros(3, dtype=float)
        self._yaw = wrap_angle(float(initial_yaw))
        self.home_position = self.position.copy()
        self._initial_yaw = self._yaw

        # Cached scalar telemetry (updated via _sync_telemetry)
        self.altitude = float(-self.position[2])
        self.speed = 0.0

    @property
    def yaw(self) -> float:
        """Current heading angle in radians [-pi, pi]."""
        return self._yaw

    @yaw.setter
    def yaw(self, value: float) -> None:
        self._yaw = wrap_angle(float(value))

    @property
    def distance_from_home(self) -> float:
        """Horizontal Euclidean distance from launch point (m)."""
        return float(np.linalg.norm(self.position[:2] - self.home_position[:2]))

    def _sync_telemetry(self) -> None:
        """Refresh derived scalar telemetry from position and velocity."""
        self.altitude = float(-self.position[2])
        self.speed = float(np.linalg.norm(self.velocity))

    def get_body_frame_relative(self, target_pos: np.ndarray) -> np.ndarray:
        """
        Transform a target NED position into horizontal yaw-aligned body coordinates
        [forward, right, down]. Subclasses with full 3-D attitude (roll, pitch, yaw)
        override this using their full SO(3) rotation matrix.
        """
        rel_inertial = np.asarray(target_pos, dtype=float) - self.position
        c, s = np.cos(self.yaw), np.sin(self.yaw)
        fwd = c * rel_inertial[0] + s * rel_inertial[1]
        right = -s * rel_inertial[0] + c * rel_inertial[1]
        down = rel_inertial[2]
        return np.array([fwd, right, down], dtype=float)

    def reset_kinematics(self, initial_pos: np.ndarray | None = None, initial_yaw: float | None = None) -> None:
        """Reset kinematic state back to launch coordinates."""
        self.position = (
            np.asarray(initial_pos, dtype=float).copy()
            if initial_pos is not None
            else self.home_position.copy()
        )
        self.velocity = np.zeros(3, dtype=float)
        self._yaw = wrap_angle(self._initial_yaw if initial_yaw is None else float(initial_yaw))
        self._sync_telemetry()

    @abstractmethod
    def update(self, dt: float, *args, **kwargs) -> None:
        """Advance vehicle dynamics by one discrete time step dt (s)."""


class BasePursuerDrone(BaseAerialVehicle):
    """
    Common base class for interceptor / pursuer multirotor plants
    (shared by 3-DOF `DroneDynamics` and 12-state `DroneDynamics6DOF`).

    Standardizes:
      - Velocity & climb-rate saturation
      - Minimum safe altitude floor & hard ground constraint
      - Standard inertial-frame velocity command interface:
            update(dt, cmd_vx, cmd_vy, cmd_vz, cmd_yaw_rate)
    """

    def __init__(
        self,
        initial_pos: np.ndarray | list | None = None,
        initial_yaw: float = 0.0,
        max_speed: float = D.BLUE_MAX_SPEED,
        max_climb_rate: float = D.BLUE_MAX_CLIMB,
        max_yaw_rate: float = D.BLUE_MAX_YAW_RATE,
        min_altitude: float = 5.0,
    ):
        super().__init__(initial_pos=initial_pos, initial_yaw=initial_yaw, default_altitude=20.0)
        self.max_speed = float(max_speed)
        self.max_climb_rate = float(max_climb_rate)
        self.max_yaw_rate = float(max_yaw_rate)
        self.min_altitude = float(min_altitude)

        # Common attitude diagnostics (0.0 in 3-DOF, populated in 6-DOF)
        self.roll = 0.0
        self.pitch = 0.0

    def _clamp_commands(
        self, cmd_vx: float, cmd_vy: float, cmd_vz: float, cmd_yaw_rate: float
    ) -> tuple[float, float, float, float]:
        """Clamp raw velocity and yaw-rate commands to airframe envelope."""
        horiz = float(np.hypot(cmd_vx, cmd_vy))
        if horiz > self.max_speed and horiz > 1e-9:
            scale = self.max_speed / horiz
            cmd_vx *= scale
            cmd_vy *= scale
        cmd_vz = float(np.clip(cmd_vz, -self.max_climb_rate, self.max_climb_rate))
        cmd_yaw_rate = float(np.clip(cmd_yaw_rate, -self.max_yaw_rate, self.max_yaw_rate))
        return float(cmd_vx), float(cmd_vy), cmd_vz, cmd_yaw_rate

    def _clamp_inertial_velocity(self) -> None:
        """Enforce horizontal speed ceiling and vertical climb/descent limits."""
        horiz_speed = float(np.linalg.norm(self.velocity[:2]))
        if horiz_speed > self.max_speed and horiz_speed > 1e-9:
            self.velocity[:2] *= self.max_speed / horiz_speed
        self.velocity[2] = float(
            np.clip(self.velocity[2], -self.max_climb_rate, self.max_climb_rate)
        )

    def _enforce_altitude_and_ground(self, airborne_only: bool = False) -> float:
        """
        Enforce minimum safe AGL floor and hard ground contact at z = 0.
        Returns climb_urgency in [0, 1] so 6-DOF plants can also damp tilt near ground.
        """
        climb_urgency = 0.0
        current_alt = -self.position[2]
        if current_alt < self.min_altitude and (not airborne_only or self.position[2] < 0.0):
            if self.min_altitude > 1e-6:
                climb_urgency = max(0.0, (self.min_altitude - current_alt) / self.min_altitude)
            self.velocity[2] = min(self.velocity[2], -self.max_climb_rate * climb_urgency)

        if self.position[2] > 0.0:
            self.position[2] = 0.0
            self.velocity[2] = min(self.velocity[2], 0.0)

        return float(climb_urgency)

    @abstractmethod
    def update(
        self,
        dt: float,
        cmd_vx: float,
        cmd_vy: float,
        cmd_vz: float,
        cmd_yaw_rate: float = 0.0,
    ) -> None:
        """Advance pursuer state under inertial NED velocity commands [vN, vE, vD]."""


class BaseTargetDrone(BaseAerialVehicle):
    """
    Common base class for non-cooperative target / evader drones.
    """

    def __init__(
        self,
        initial_pos: np.ndarray | list | None = None,
        speed: float = D.RED_SPEED,
        altitude: float = 20.0,
    ):
        super().__init__(initial_pos=initial_pos, initial_yaw=0.0, default_altitude=altitude)
        self.target_speed = float(speed)
        self.nominal_altitude = float(altitude)
        self.time = 0.0

    def _update_heading_from_velocity(self) -> None:
        horiz_speed = float(np.linalg.norm(self.velocity[:2]))
        if horiz_speed > 0.1:
            self.yaw = float(np.arctan2(self.velocity[1], self.velocity[0]))
