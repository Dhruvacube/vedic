"""
Centralized Drone Configuration — Engine, Airframe, and AG Parameters.

A single DroneConfig dataclass holds EVERY tunable parameter for:
  - Airframe (mass, arm length, inertia tensor)
  - Propulsion (motor count, max thrust per motor, motor response)
  - Aerodynamics (drag coefficient, frontal area, air density)
  - Performance (max speed, climb rate, yaw rate, tilt angle)
  - Attitude Controller (roll/pitch/yaw PID gains)
  - Motor Mixing (maps body torques + thrust → individual motor RPMs)
  - Guidance (PN nav constant, pursuit speed, max accel)
  - Fuzzy Controller (max speed, max yaw rate)
  - FSM (kill radius, geofence, tactical altitude, search yaw rate)
  - Camera (FOV, resolution, noise, max range)

Usage:
    from src.engine_config import DroneConfig

    # Default blue defender
    blue_cfg = DroneConfig.default_blue()

    # Custom via dict override
    custom = DroneConfig.from_dict({'mass': 2.5, 'max_speed': 25.0})

    # Feed into dynamics
    drone = DroneDynamics6DOF(config=blue_cfg)
"""

from __future__ import annotations
import json
import numpy as np
from dataclasses import dataclass, field, asdict
from pathlib import Path
from . import defaults as D


@dataclass
class MotorMixerConfig:
    """
    Motor mixing matrix configuration for multirotor.

    For a standard quadrotor in X-configuration:
      Motor layout (top view):
        1 (CW)   2 (CCW)
           \\   /
            \\ /
            / \\
           /   \\
        3 (CCW)  4 (CW)

    The mixer maps [Thrust, Roll_torque, Pitch_torque, Yaw_torque]
    to individual motor thrust fractions [m1, m2, m3, m4].
    """
    num_motors: int = 4

    # Mixer matrix rows = motors, cols = [Thrust, Roll, Pitch, Yaw]
    # Standard X-quad: each motor is at 45° from body axes
    # Positive roll  = body tilts RIGHT  (motors 1,4 increase)
    # Positive pitch = body tilts FORWARD (motors 1,2 increase)
    # Positive yaw   = body turns CW     (CW motors 1,4 increase)
    mixer_matrix: np.ndarray = field(default=None)

    def __post_init__(self):
        if self.mixer_matrix is None:
            # Standard X-quad mixer
            # [T,  Roll,   Pitch,  Yaw  ]
            self.mixer_matrix = np.array([
                [1.0,  -1.0,   1.0,   1.0],   # Motor 1: front-left  (CW)
                [1.0,   1.0,   1.0,  -1.0],   # Motor 2: front-right (CCW)
                [1.0,   1.0,  -1.0,   1.0],   # Motor 3: rear-right  (CW)
                [1.0,  -1.0,  -1.0,  -1.0],   # Motor 4: rear-left   (CCW)
            ]) * 0.25  # Each motor contributes 1/4 of total thrust


@dataclass
class AttitudeControllerConfig:
    """PID gains for the inner-loop attitude controller (Pixhawk model)."""
    # Roll PID
    roll_kp: float = 6.0
    roll_ki: float = 0.5
    roll_kd: float = 1.2

    # Pitch PID
    pitch_kp: float = 6.0
    pitch_ki: float = 0.5
    pitch_kd: float = 1.2

    # Yaw rate PID
    yaw_kp: float = 4.0
    yaw_ki: float = 0.3
    yaw_kd: float = 0.8

    # Altitude rate PID
    alt_kp: float = 2.0
    alt_ki: float = 0.1
    alt_kd: float = 0.6

    # Rate limits
    max_roll_rate: float = np.radians(300)     # rad/s
    max_pitch_rate: float = np.radians(300)    # rad/s
    max_yaw_rate_inner: float = np.radians(200)  # rad/s


@dataclass
class DroneConfig:
    """
    Complete drone configuration — airframe, propulsion, guidance, and AG.

    All tunable parameters in one place. Factory methods provide
    validated presets; from_dict() enables runtime customization.
    """

    # ── Airframe ──
    mass: float = 1.5                          # kg
    arm_length: float = 0.25                   # m (motor-to-center)
    inertia_xx: float = 0.0347                 # kg·m² (roll)
    inertia_yy: float = 0.0347                 # kg·m² (pitch)
    inertia_zz: float = 0.0617                 # kg·m² (yaw)

    # ── Propulsion ──
    num_motors: int = 4
    max_thrust_per_motor: float = 8.0          # N per motor
    motor_time_constant: float = 0.05          # s (motor spin-up lag)
    min_throttle: float = 0.05                 # fraction [0,1]
    max_throttle: float = 1.0                  # fraction [0,1]

    # ── Aerodynamics ──
    drag_coefficient: float = 0.47             # Cd (sphere ~ 0.47)
    frontal_area: float = 0.04                 # m² (projected area)
    air_density: float = 1.225                 # kg/m³ (sea level ISA)
    parasitic_drag: float = 0.02               # additional linear drag

    # ── Performance Limits ──
    max_speed: float = D.BLUE_MAX_SPEED        # m/s horizontal
    max_climb_rate: float = D.BLUE_MAX_CLIMB   # m/s vertical
    max_yaw_rate: float = D.BLUE_MAX_YAW_RATE  # rad/s
    max_tilt_angle: float = np.radians(45)     # rad (max roll/pitch)
    response_time: float = D.BLUE_RESPONSE_TIME  # s (velocity lag)

    # ── Guidance ──
    nav_constant: float = D.NAV_CONSTANT
    pursuit_speed: float = D.PURSUIT_SPEED
    max_accel: float = D.MAX_ACCEL
    speed_cap_multiplier: float = D.SPEED_CAP_MULTIPLIER

    # ── Fuzzy Controller ──
    fuzzy_max_speed: float = D.FUZZY_MAX_SPEED
    fuzzy_max_yaw_rate: float = D.FUZZY_MAX_YAW_RATE

    # ── FSM ──
    tactical_altitude: float = D.TACTICAL_ALTITUDE
    search_yaw_rate: float = D.SEARCH_YAW_RATE
    target_lost_timeout: float = D.TARGET_LOST_TIMEOUT
    kill_radius: float = D.KILL_RADIUS
    engage_duration: float = D.ENGAGE_DURATION
    persistence_frames: int = D.PERSISTENCE_FRAMES
    geofence_radius: float = D.GEOFENCE_RADIUS
    max_altitude: float = D.MAX_ALTITUDE

    # ── Camera ──
    camera_fov_h: float = D.CAMERA_FOV_H
    camera_max_range: float = D.CAMERA_MAX_RANGE
    camera_image_width: int = D.CAMERA_IMAGE_WIDTH
    camera_image_height: int = D.CAMERA_IMAGE_HEIGHT
    camera_pixel_noise: float = D.CAMERA_PIXEL_NOISE
    camera_detection_prob: float = D.CAMERA_DETECTION_PROB

    # ── IBVS ──
    ibvs_pursuit_speed: float = D.IBVS_PURSUIT_SPEED
    ibvs_yaw_kp: float = D.IBVS_YAW_KP
    ibvs_yaw_ki: float = D.IBVS_YAW_KI
    ibvs_yaw_kd: float = D.IBVS_YAW_KD

    # ── Sub-configs ──
    motor_mixer: MotorMixerConfig = field(default_factory=MotorMixerConfig)
    attitude_ctrl: AttitudeControllerConfig = field(
        default_factory=AttitudeControllerConfig
    )

    # ═══════════════════════════════  Derived properties  ═══════
    @property
    def total_max_thrust(self) -> float:
        """Maximum total thrust from all motors (N)."""
        return self.num_motors * self.max_thrust_per_motor

    @property
    def thrust_to_weight(self) -> float:
        """Maximum thrust-to-weight ratio."""
        return self.total_max_thrust / (self.mass * 9.81)

    @property
    def hover_throttle(self) -> float:
        """Throttle fraction to hover (0-1)."""
        return (self.mass * 9.81) / self.total_max_thrust

    @property
    def inertia_matrix(self) -> np.ndarray:
        """3×3 diagonal inertia tensor."""
        return np.diag([self.inertia_xx, self.inertia_yy, self.inertia_zz])

    @property
    def inertia_inv(self) -> np.ndarray:
        """Inverse of the inertia tensor."""
        return np.diag([1.0 / self.inertia_xx,
                        1.0 / self.inertia_yy,
                        1.0 / self.inertia_zz])

    # ═══════════════════════════════  Motor Mixing  ═══════════

    def mix_motors(self, thrust_cmd: float, roll_torque: float,
                   pitch_torque: float, yaw_torque: float) -> np.ndarray:
        """
        Motor mixing: map commanded body-frame thrust + torques to
        individual motor thrust fractions.

        Args:
            thrust_cmd:   Total commanded thrust (N)
            roll_torque:  Desired roll  torque (N·m)
            pitch_torque: Desired pitch torque (N·m)
            yaw_torque:   Desired yaw   torque (N·m)

        Returns:
            Array of per-motor thrust values (N), clipped to [0, max].
        """
        cmd_vec = np.array([thrust_cmd, roll_torque, pitch_torque, yaw_torque])
        motor_thrusts = self.motor_mixer.mixer_matrix @ cmd_vec
        # Clip each motor to valid range
        per_motor_max = self.max_thrust_per_motor
        motor_thrusts = np.clip(motor_thrusts, 0.0, per_motor_max)
        return motor_thrusts

    # ═══════════════════════════════  Factory methods  ═══════════

    @classmethod
    def default_blue(cls) -> DroneConfig:
        """Default Blue Team (defender/hunter) configuration."""
        return cls()

    @classmethod
    def default_red(cls) -> DroneConfig:
        """Default Red Team (target/adversary) configuration."""
        return cls(
            mass=1.2,
            arm_length=0.20,
            max_speed=8.0,
            max_climb_rate=5.0,
            max_thrust_per_motor=6.0,
            drag_coefficient=0.35,
            frontal_area=0.03,
        )

    @classmethod
    def from_dict(cls, overrides: dict) -> DroneConfig:
        """
        Create a DroneConfig with selective overrides.

        Args:
            overrides: Dict of parameter names → values.
                       Nested dicts 'motor_mixer' and 'attitude_ctrl'
                       are handled specially.
        """
        cfg = cls()
        mixer_overrides = overrides.pop('motor_mixer', None)
        att_overrides = overrides.pop('attitude_ctrl', None)

        for key, val in overrides.items():
            if hasattr(cfg, key):
                setattr(cfg, key, val)

        if mixer_overrides and isinstance(mixer_overrides, dict):
            for key, val in mixer_overrides.items():
                if hasattr(cfg.motor_mixer, key):
                    setattr(cfg.motor_mixer, key, val)

        if att_overrides and isinstance(att_overrides, dict):
            for key, val in att_overrides.items():
                if hasattr(cfg.attitude_ctrl, key):
                    setattr(cfg.attitude_ctrl, key, val)

        return cfg

    @classmethod
    def from_json(cls, json_path: str) -> DroneConfig:
        """Load config from a JSON file."""
        with open(json_path, 'r') as f:
            data = json.load(f)
        return cls.from_dict(data)

    def to_dict(self) -> dict:
        """Serialize to a plain dict (JSON-safe)."""
        d = {}
        for key, val in self.__dict__.items():
            if isinstance(val, np.ndarray):
                d[key] = val.tolist()
            elif isinstance(val, (MotorMixerConfig, AttitudeControllerConfig)):
                sub = {}
                for sk, sv in val.__dict__.items():
                    sub[sk] = sv.tolist() if isinstance(sv, np.ndarray) else sv
                d[key] = sub
            else:
                d[key] = val
        return d

    def to_json(self, json_path: str):
        """Save config to a JSON file."""
        with open(json_path, 'w') as f:
            json.dump(self.to_dict(), f, indent=2)

    def summary(self) -> str:
        """Human-readable summary string."""
        lines = [
            "═══ Drone Configuration ═══",
            f"  Mass:             {self.mass:.2f} kg",
            f"  Arm length:       {self.arm_length:.3f} m",
            f"  Motors:           {self.num_motors}",
            f"  Max thrust/motor: {self.max_thrust_per_motor:.1f} N",
            f"  Total max thrust: {self.total_max_thrust:.1f} N",
            f"  T/W ratio:        {self.thrust_to_weight:.2f}",
            f"  Hover throttle:   {self.hover_throttle:.1%}",
            f"  Max speed:        {self.max_speed:.1f} m/s",
            f"  Max climb:        {self.max_climb_rate:.1f} m/s",
            f"  Max yaw rate:     {np.degrees(self.max_yaw_rate):.0f} °/s",
            f"  Max tilt:         {np.degrees(self.max_tilt_angle):.0f} °",
            f"  Cd:               {self.drag_coefficient:.3f}",
            f"  Frontal area:     {self.frontal_area:.4f} m²",
            f"  Nav constant:     {self.nav_constant:.1f}",
            f"  Pursuit speed:    {self.pursuit_speed:.1f} m/s",
            f"  Kill radius:      {self.kill_radius:.1f} m",
            f"  Geofence:         {self.geofence_radius:.0f} m",
            "═══════════════════════════",
        ]
        return "\n".join(lines)
