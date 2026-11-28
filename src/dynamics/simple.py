"""
3-DOF Pursuer Dynamics & Unified Target Drone Models.

Both classes derive from `src.models`:
  - `DroneDynamics(BasePursuerDrone)` : 3-DOF velocity-lag outer-loop multirotor plant
  - `TargetDrone(BaseTargetDrone)`    : Scripted & stochastic evader supporting both
    SPACE 2026 patterns (`figure8`, `circle`, `random`, `straight`, `evasive`) and
    T-AES adversarial maneuvers (`turn`, `weave`, `jink`, `break`).
"""

from __future__ import annotations

import numpy as np

from ..models.drone_base import BasePursuerDrone, BaseTargetDrone
from ..utils import body_to_inertial
from .. import defaults as D


class DroneDynamics(BasePursuerDrone):
    """
    Simplified 3-DOF multirotor dynamics (NED position + heading).

    Models closed-loop Pixhawk/PX4 velocity tracking via a first-order lag `tau`
    and linear aerodynamic damping. Accepts inertial-frame NED velocity commands
    `[vN, vE, vD]` by default (matching `DroneDynamics6DOF`, `VEDICController`,
    and `VEDICXController`), or body-frame commands if `command_frame='body'`.
    """

    def __init__(
        self,
        initial_pos: np.ndarray | None = None,
        initial_yaw: float = 0.0,
        max_speed: float = D.BLUE_MAX_SPEED,
        max_climb_rate: float = D.BLUE_MAX_CLIMB,
        max_yaw_rate: float = D.BLUE_MAX_YAW_RATE,
        response_time: float = D.BLUE_RESPONSE_TIME,
        drag_coefficient: float = D.BLUE_DRAG_COEFFICIENT,
        min_altitude: float = 5.0,
        command_frame: str = "inertial",
    ):
        super().__init__(
            initial_pos=initial_pos,
            initial_yaw=initial_yaw,
            max_speed=max_speed,
            max_climb_rate=max_climb_rate,
            max_yaw_rate=max_yaw_rate,
            min_altitude=min_altitude,
        )
        self.tau = float(response_time)
        self.drag = float(drag_coefficient)
        self.command_frame = command_frame
        self.yaw_rate = 0.0

    def update(
        self,
        dt: float,
        cmd_vx: float,
        cmd_vy: float,
        cmd_vz: float,
        cmd_yaw_rate: float = 0.0,
    ) -> None:
        if dt <= 0.0:
            return

        cmd_vx, cmd_vy, cmd_vz, cmd_yaw_rate = self._clamp_commands(
            cmd_vx, cmd_vy, cmd_vz, cmd_yaw_rate
        )

        cmd_vec = np.array([cmd_vx, cmd_vy, cmd_vz], dtype=float)
        if self.command_frame == "body":
            cmd_inertial = body_to_inertial(cmd_vec, self.yaw)
        else:
            cmd_inertial = cmd_vec

        # First-order closed-loop velocity response + linear drag
        alpha = dt / (self.tau + dt)
        self.velocity = self.velocity * (1.0 - alpha) + cmd_inertial * alpha
        self.velocity *= max(0.0, 1.0 - self.drag * dt)

        # Shared envelope, position integration, and altitude floor
        self._clamp_inertial_velocity()
        self.position += self.velocity * dt
        self._enforce_altitude_and_ground(airborne_only=True)

        # Yaw lag & wrap
        self.yaw_rate = self.yaw_rate * (1.0 - alpha) + cmd_yaw_rate * alpha
        self.yaw = self.yaw + self.yaw_rate * dt
        self._sync_telemetry()


class TargetDrone(BaseTargetDrone):
    """
    Simulated adversary / evader drone supporting 9 flight patterns:
      - SPACE 2026 trajectories : `figure8`, `circle`, `random`, `straight`, `evasive`
      - T-AES agile maneuvers   : `turn`, `weave`, `jink`, `break`
    """

    PATTERNS = (
        "figure8",
        "circle",
        "random",
        "straight",
        "evasive",
        "turn",
        "weave",
        "jink",
        "break",
    )

    def __init__(
        self,
        initial_pos: np.ndarray | None = None,
        pattern: str = "figure8",
        speed: float = D.RED_SPEED,
        pattern_radius: float = D.PATTERN_RADIUS,
        altitude: float = 20.0,
        max_lat_accel: float = 6.0,
        rng: np.random.Generator | None = None,
    ):
        init_p = (
            np.asarray(initial_pos, dtype=float).copy()
            if initial_pos is not None
            else np.array([80.0, 0.0, -float(altitude)], dtype=float)
        )
        super().__init__(initial_pos=init_p, speed=speed, altitude=altitude)

        self.pattern = pattern
        self.speed = float(speed)
        self.radius = float(pattern_radius)
        self.altitude = float(altitude)
        self.max_lat_accel = float(max_lat_accel)
        self._center = self.position[:2].copy()
        self._rng = rng or np.random.default_rng()

        # Random walk state
        self._rng_direction = float(self._rng.random() * 2.0 * np.pi)
        self._rng_change_interval = 3.0
        self._rng_timer = 0.0

        # Heading-rate maneuver state (for 'turn', 'weave', 'jink', 'break')
        self._psi = float(self._rng.uniform(-np.pi, np.pi)) if pattern in ("turn", "weave", "jink", "break") else 0.0
        self._jink_sign = float(self._rng.choice([-1.0, 1.0]))
        self._breaking = False
        self._break_sign = 1.0
        self._break_range = 25.0

    def update(self, dt: float, pursuer_pos: np.ndarray | None = None) -> None:
        if dt <= 0.0:
            return
        self.time += dt

        if self.pattern == "figure8":
            self._fly_figure8(dt)
        elif self.pattern == "circle":
            self._fly_circle(dt)
        elif self.pattern == "random":
            self._fly_random(dt)
        elif self.pattern == "straight":
            self._fly_straight(dt)
        elif self.pattern == "evasive":
            self._fly_evasive(dt)
        elif self.pattern in ("turn", "weave", "jink", "break"):
            self._fly_agile_maneuver(dt, pursuer_pos)

        self._update_heading_from_velocity()
        self.altitude = float(-self.position[2])

    def _fly_figure8(self, dt: float) -> None:
        omega = self.speed / max(self.radius, 1e-6)
        t = self.time
        tx = self._center[0] + self.radius * np.sin(omega * t)
        ty = self._center[1] + self.radius * np.sin(omega * t) * np.cos(omega * t)
        new_pos = np.array([tx, ty, -self.nominal_altitude], dtype=float)
        self.velocity = (new_pos - self.position) / dt
        self.position = new_pos

    def _fly_circle(self, dt: float) -> None:
        omega = self.speed / max(self.radius, 1e-6)
        t = self.time
        tx = self._center[0] + self.radius * np.cos(omega * t)
        ty = self._center[1] + self.radius * np.sin(omega * t)
        new_pos = np.array([tx, ty, -self.nominal_altitude], dtype=float)
        self.velocity = (new_pos - self.position) / dt
        self.position = new_pos

    def _fly_random(self, dt: float) -> None:
        self._rng_timer += dt
        if self._rng_timer > self._rng_change_interval:
            self._rng_direction += float((self._rng.random() - 0.5) * np.pi)
            self._rng_timer = 0.0
        vx = self.speed * np.cos(self._rng_direction)
        vy = self.speed * np.sin(self._rng_direction)
        self.velocity = np.array([vx, vy, 0.0], dtype=float)
        self.position += self.velocity * dt
        self.position[2] = -self.nominal_altitude

    def _fly_straight(self, dt: float) -> None:
        if np.linalg.norm(self.velocity) < 0.1:
            self.velocity = np.array([self.speed, 0.0, 0.0], dtype=float)
        self.position += self.velocity * dt
        self.position[2] = -self.nominal_altitude

    def _fly_evasive(self, dt: float) -> None:
        omega = self.speed / max(self.radius * 0.5, 1e-6)
        t = self.time
        tx = (
            self._center[0]
            + self.radius * np.sin(omega * t)
            + self.radius * 0.3 * np.sin(3.7 * omega * t)
        )
        ty = (
            self._center[1]
            + self.radius * np.cos(1.3 * omega * t)
            + self.radius * 0.2 * np.cos(2.1 * omega * t)
        )
        alt_var = self.nominal_altitude + 3.0 * np.sin(0.5 * omega * t)
        new_pos = np.array([tx, ty, -alt_var], dtype=float)
        self.velocity = (new_pos - self.position) / dt
        self.position = new_pos

    def _fly_agile_maneuver(self, dt: float, pursuer_pos: np.ndarray | None) -> None:
        """T-AES lateral-acceleration maneuver generator (turn, weave, jink, break)."""
        a_lat = 0.0
        if self.pattern == "turn":
            a_lat = 0.75 * self.max_lat_accel
        elif self.pattern == "weave":
            a_lat = 0.85 * self.max_lat_accel * np.sin(2.0 * np.pi * self.time / 3.5)
        elif self.pattern == "jink":
            if self._rng.random() < dt / 1.5:
                self._jink_sign *= -1.0
            a_lat = self._jink_sign * self.max_lat_accel
        elif self.pattern == "break" and pursuer_pos is not None:
            rel = self.position - np.asarray(pursuer_pos, dtype=float)
            rng = float(np.linalg.norm(rel))
            n_vec = np.array([-np.sin(self._psi), np.cos(self._psi)], dtype=float)
            if not self._breaking and rng < self._break_range:
                side = float(np.sign(np.dot(n_vec, rel[:2])))
                self._break_sign = side if side != 0.0 else 1.0
                self._breaking = True
            if self._breaking and rng > 1.5 * self._break_range:
                self._breaking = False
            if self._breaking:
                a_lat = self._break_sign * self.max_lat_accel

        self._psi += (a_lat / max(self.speed, 0.5)) * dt
        vz = 1.2 * np.sin(2.0 * np.pi * self.time / 6.0)
        alt_agl = -self.position[2]
        if alt_agl < 10.0 and vz > 0.0:
            vz = -abs(vz)
        elif alt_agl > 55.0 and vz < 0.0:
            vz = abs(vz)

        self.velocity = np.array(
            [self.speed * np.cos(self._psi), self.speed * np.sin(self._psi), vz],
            dtype=float,
        )
        self.position += self.velocity * dt
