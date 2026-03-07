"""
6DOF Drone Dynamics with Motor Mixing and Attitude Controller.

Full rigid-body quadrotor simulation:
  - 12-state model: [x, y, z, vx, vy, vz, roll, pitch, yaw, p, q, r]
  - Motor mixing: body torques → individual motor thrusts
  - Inner-loop attitude PID (models Pixhawk ArduPilot)
  - Quadratic aerodynamic drag
  - Thrust-based acceleration with motor response lag
  - Ground constraint and tilt limits

The outer loop (guidance/FSM) sends velocity commands; the attitude
controller converts these into roll/pitch/yaw/thrust commands; the
motor mixer distributes to individual motors; rigid-body dynamics
integrate the result.

Reference: Section 5 — Drone Dynamics Model
"""

import numpy as np
from ..utils import wrap_angle, body_to_inertial, rotation_matrix_z
from ..engine_config import DroneConfig
from .. import defaults as D


# ═══════════════════════════════════════════════════
#  Constants
# ═══════════════════════════════════════════════════
GRAVITY = 9.81  # m/s²


class AttitudeController:
    """
    Inner-loop PID attitude controller (Pixhawk model).

    Converts desired roll/pitch/yaw_rate/thrust into body-frame
    torques [tau_x, tau_y, tau_z] and total thrust T.

    This is what ArduPilot/PX4 does internally — we model it
    explicitly so the algorithm is transparent.
    """

    def __init__(self, config: DroneConfig):
        self.cfg = config
        att = config.attitude_ctrl

        # Roll PID state
        self._roll_integral = 0.0
        self._roll_prev_err = 0.0

        # Pitch PID state
        self._pitch_integral = 0.0
        self._pitch_prev_err = 0.0

        # Yaw rate PID state
        self._yaw_integral = 0.0
        self._yaw_prev_err = 0.0

        # Altitude rate PID state
        self._alt_integral = 0.0
        self._alt_prev_err = 0.0

    def compute(self, dt: float,
                roll: float, pitch: float, yaw: float,
                p: float, q: float, r: float,
                desired_roll: float, desired_pitch: float,
                desired_yaw_rate: float, desired_vz: float,
                current_vz: float) -> tuple:
        """
        Compute torques and thrust from attitude errors.

        Args:
            dt: time step
            roll, pitch, yaw: current Euler angles (rad)
            p, q, r: current body angular rates (rad/s)
            desired_roll: commanded roll angle (rad)
            desired_pitch: commanded pitch angle (rad)
            desired_yaw_rate: commanded yaw rate (rad/s)
            desired_vz: commanded vertical velocity (m/s, NED: neg=up)
            current_vz: current vertical velocity (m/s, NED)

        Returns:
            (total_thrust, tau_roll, tau_pitch, tau_yaw) in N and N·m
        """
        att = self.cfg.attitude_ctrl
        arm = self.cfg.arm_length

        # ── Roll PID ──
        roll_err = desired_roll - roll
        self._roll_integral += roll_err * dt
        self._roll_integral = np.clip(self._roll_integral, -5.0, 5.0)
        roll_d = (roll_err - self._roll_prev_err) / dt if dt > 0 else 0.0
        self._roll_prev_err = roll_err

        desired_p = (att.roll_kp * roll_err +
                     att.roll_ki * self._roll_integral +
                     att.roll_kd * roll_d)
        desired_p = np.clip(desired_p, -att.max_roll_rate, att.max_roll_rate)

        # Torque = Ixx * (desired_rate - current_rate) * gain
        tau_roll = self.cfg.inertia_xx * (desired_p - p) * 10.0

        # ── Pitch PID ──
        pitch_err = desired_pitch - pitch
        self._pitch_integral += pitch_err * dt
        self._pitch_integral = np.clip(self._pitch_integral, -5.0, 5.0)
        pitch_d = (pitch_err - self._pitch_prev_err) / dt if dt > 0 else 0.0
        self._pitch_prev_err = pitch_err

        desired_q = (att.pitch_kp * pitch_err +
                     att.pitch_ki * self._pitch_integral +
                     att.pitch_kd * pitch_d)
        desired_q = np.clip(desired_q, -att.max_pitch_rate, att.max_pitch_rate)

        tau_pitch = self.cfg.inertia_yy * (desired_q - q) * 10.0

        # ── Yaw rate PID ──
        yaw_err = desired_yaw_rate - r
        self._yaw_integral += yaw_err * dt
        self._yaw_integral = np.clip(self._yaw_integral, -3.0, 3.0)
        yaw_d = (yaw_err - self._yaw_prev_err) / dt if dt > 0 else 0.0
        self._yaw_prev_err = yaw_err

        tau_yaw = (att.yaw_kp * yaw_err +
                   att.yaw_ki * self._yaw_integral +
                   att.yaw_kd * yaw_d) * self.cfg.inertia_zz

        # ── Thrust (altitude rate control) ──
        vz_err = desired_vz - current_vz
        self._alt_integral += vz_err * dt
        self._alt_integral = np.clip(self._alt_integral, -5.0, 5.0)
        alt_d = (vz_err - self._alt_prev_err) / dt if dt > 0 else 0.0
        self._alt_prev_err = vz_err

        thrust_adjust = (att.alt_kp * vz_err +
                         att.alt_ki * self._alt_integral +
                         att.alt_kd * alt_d) * self.cfg.mass

        # Hover thrust + adjustment
        # In NED, gravity is +9.81 in Z; to hover we need thrust = m*g upward
        hover_thrust = self.cfg.mass * GRAVITY
        # thrust_adjust is negative when we want to climb (desired_vz < 0 in NED)
        total_thrust = hover_thrust - thrust_adjust
        total_thrust = np.clip(total_thrust, 0.0, self.cfg.total_max_thrust)

        return total_thrust, tau_roll, tau_pitch, tau_yaw

    def reset(self):
        """Reset all PID integrators."""
        self._roll_integral = 0.0
        self._roll_prev_err = 0.0
        self._pitch_integral = 0.0
        self._pitch_prev_err = 0.0
        self._yaw_integral = 0.0
        self._yaw_prev_err = 0.0
        self._alt_integral = 0.0
        self._alt_prev_err = 0.0


class DroneDynamics6DOF:
    """
    Full 6DOF rigid-body quadrotor dynamics.

    State vector: [x, y, z, vx, vy, vz, roll, pitch, yaw, p, q, r]

    Pipeline:
      1. Outer loop sends velocity commands (vx, vy, vz body-frame, yaw_rate)
      2. Velocity commands → desired roll/pitch angles (tilt-to-translate)
      3. Attitude controller → torques + thrust
      4. Motor mixer → individual motor thrusts
      5. Rigid-body integration → new state

    This models the FULL control chain so we can validate that
    the algorithm works end-to-end.
    """

    def __init__(self, config: DroneConfig = None,
                 initial_pos: np.ndarray = None,
                 initial_yaw: float = 0.0):
        """
        Args:
            config: Full drone configuration. Uses default_blue() if None.
            initial_pos: [x, y, z] in NED (z negative = altitude)
            initial_yaw: Initial heading in radians
        """
        self.cfg = config or DroneConfig.default_blue()

        # ── Position & velocity (NED inertial) ──
        self.position = initial_pos.copy() if initial_pos is not None \
            else np.array([0.0, 0.0, -20.0])
        self.velocity = np.zeros(3)

        # ── Attitude (Euler angles, rad) ──
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = initial_yaw

        # ── Angular rates (body frame, rad/s) ──
        self.p = 0.0  # roll rate
        self.q = 0.0  # pitch rate
        self.r = 0.0  # yaw rate (body frame)

        # ── Motor states ──
        self.motor_thrusts = np.ones(self.cfg.num_motors) * \
            (self.cfg.mass * GRAVITY / self.cfg.num_motors)  # hover
        self.motor_commands = self.motor_thrusts.copy()

        # ── Sub-controllers ──
        self.attitude_ctrl = AttitudeController(self.cfg)

        # ── Velocity command lag (outer loop response) ──
        self._vel_cmd_filtered = np.zeros(3)

        # ── Telemetry ──
        self.altitude = -self.position[2]
        self.speed = 0.0
        self.home_position = self.position.copy()

        # ── Diagnostics ──
        self.total_thrust = self.cfg.mass * GRAVITY
        self.drag_force = np.zeros(3)

    def update(self, dt: float, cmd_vx: float, cmd_vy: float,
               cmd_vz: float, cmd_yaw_rate: float):
        """
        Full 6DOF update step.

        The outer-loop sends body-frame velocity commands, which get
        converted through the full pipeline: velocity → attitude →
        torques → motor mixing → rigid-body dynamics.

        Args:
            dt: Time step (seconds)
            cmd_vx: Forward velocity command (m/s, body frame)
            cmd_vy: Lateral velocity command (m/s, body frame)
            cmd_vz: Vertical velocity command (m/s, NED: positive=down)
            cmd_yaw_rate: Yaw rate command (rad/s)
        """
        if dt <= 0:
            return

        # ━━━ Step 1: Clamp commands ━━━
        cmd_vx = np.clip(cmd_vx, -self.cfg.max_speed, self.cfg.max_speed)
        cmd_vy = np.clip(cmd_vy, -self.cfg.max_speed, self.cfg.max_speed)
        cmd_vz = np.clip(cmd_vz, -self.cfg.max_climb_rate, self.cfg.max_climb_rate)
        cmd_yaw_rate = np.clip(cmd_yaw_rate, -self.cfg.max_yaw_rate, self.cfg.max_yaw_rate)

        # ━━━ Step 2: Accept inertial-frame velocity targets ━━━
        # VEDIC outputs inertial [vN, vE, vD] commands directly.
        # NO filtering — motor dynamics and attitude PID provide natural lag.
        cmd_vn = cmd_vx
        cmd_ve = cmd_vy
        cmd_vd = cmd_vz

        # ━━━ Step 3: Inertial velocity error → Desired attitude ━━━
        vn_err = cmd_vn - self.velocity[0]
        ve_err = cmd_ve - self.velocity[1]
        
        # Rotate inertial error to body frame for roll/pitch mapping
        cy, sy = np.cos(self.yaw), np.sin(self.yaw)
        vx_err_body = vn_err * cy + ve_err * sy
        vy_err_body = -vn_err * sy + ve_err * cy

        # P-control: velocity error → desired tilt angle
        kv = 0.5  # velocity-to-angle gain (moderate for stable response)
        desired_pitch = np.clip(-kv * vx_err_body,
                                -self.cfg.max_tilt_angle,
                                self.cfg.max_tilt_angle)
        desired_roll = np.clip(kv * vy_err_body,
                               -self.cfg.max_tilt_angle,
                               self.cfg.max_tilt_angle)

        # ━━━ Step 4: Attitude controller → torques + thrust ━━━
        total_thrust, tau_roll, tau_pitch, tau_yaw = \
            self.attitude_ctrl.compute(
                dt,
                self.roll, self.pitch, self.yaw,
                self.p, self.q, self.r,
                desired_roll, desired_pitch,
                cmd_yaw_rate, cmd_vd,
                self.velocity[2]
            )
        self.total_thrust = total_thrust

        # ━━━ Step 5: Motor mixing ━━━
        self.motor_commands = self.cfg.mix_motors(
            total_thrust, tau_roll, tau_pitch, tau_yaw
        )

        # Motor response lag (first-order)
        motor_alpha = dt / (self.cfg.motor_time_constant + dt)
        self.motor_thrusts = (self.motor_thrusts * (1 - motor_alpha) +
                              self.motor_commands * motor_alpha)

        # ━━━ Step 6: Compute net force & torque from motors ━━━
        # Total thrust (sum of all motors, along body -Z in NED body frame)
        T = np.sum(self.motor_thrusts)
        arm = self.cfg.arm_length

        # Torques from motor thrust differentials
        # X-config geometry:
        #   Roll  torque = arm * (-m1 + m2 + m3 - m4) / sqrt(2)
        #   Pitch torque = arm * ( m1 + m2 - m3 - m4) / sqrt(2)
        #   Yaw   torque = kappa * ( m1 - m2 + m3 - m4)  [reaction torque]
        m = self.motor_thrusts
        inv_sqrt2 = 1.0 / np.sqrt(2.0)
        kappa = 0.02  # torque-to-thrust ratio for yaw

        L = arm * inv_sqrt2 * (-m[0] + m[1] + m[2] - m[3])  # roll
        M = arm * inv_sqrt2 * (m[0] + m[1] - m[2] - m[3])   # pitch
        N = kappa * (m[0] - m[1] + m[2] - m[3])              # yaw

        # ━━━ Step 7: Aerodynamic drag ━━━
        airspeed = np.linalg.norm(self.velocity)
        if airspeed > 0.1:
            # Quadratic drag: F = 0.5 * rho * Cd * A * v²
            drag_mag = (0.5 * self.cfg.air_density * self.cfg.drag_coefficient *
                        self.cfg.frontal_area * airspeed ** 2)
            # Add parasitic linear drag
            drag_mag += self.cfg.parasitic_drag * airspeed * self.cfg.mass
            drag_dir = -self.velocity / airspeed
            self.drag_force = drag_dir * drag_mag
        else:
            self.drag_force = np.zeros(3)

        # ━━━ Step 8: Rigid-body rotation dynamics ━━━
        # Euler's equations: I * omega_dot = torque - omega × (I * omega)
        Ixx = self.cfg.inertia_xx
        Iyy = self.cfg.inertia_yy
        Izz = self.cfg.inertia_zz

        p_dot = (L - (Izz - Iyy) * self.q * self.r) / Ixx
        q_dot = (M - (Ixx - Izz) * self.p * self.r) / Iyy
        # Add yaw damping to stabilize yaw drift from motor coupling
        yaw_damping = -0.5 * self.r  # Friction-like damping
        r_dot = (N + yaw_damping - (Iyy - Ixx) * self.p * self.q) / Izz

        self.p += p_dot * dt
        self.q += q_dot * dt
        self.r += r_dot * dt

        # ━━━ Step 9: Euler angle kinematics ━━━
        # phi_dot   = p + (q sin(phi) + r cos(phi)) tan(theta)
        # theta_dot = q cos(phi) - r sin(phi)
        # psi_dot   = (q sin(phi) + r cos(phi)) / cos(theta)
        sp, cp = np.sin(self.roll), np.cos(self.roll)
        st, ct = np.sin(self.pitch), np.cos(self.pitch)

        if abs(ct) < 1e-6:
            ct = 1e-6  # prevent gimbal lock singularity

        roll_dot = self.p + (self.q * sp + self.r * cp) * (st / ct)
        pitch_dot = self.q * cp - self.r * sp
        yaw_dot = (self.q * sp + self.r * cp) / ct

        self.roll += roll_dot * dt
        self.pitch += pitch_dot * dt
        self.yaw += yaw_dot * dt
        self.yaw = wrap_angle(self.yaw)

        # Clamp attitude for stability
        self.roll = np.clip(self.roll,
                            -self.cfg.max_tilt_angle * 1.2,
                            self.cfg.max_tilt_angle * 1.2)
        self.pitch = np.clip(self.pitch,
                             -self.cfg.max_tilt_angle * 1.2,
                             self.cfg.max_tilt_angle * 1.2)

        # ━━━ Step 10: Translational dynamics ━━━
        # Thrust vector in body frame: [0, 0, -T] (up in body = -Z_body)
        thrust_body = np.array([0.0, 0.0, -T])

        # Rotate to inertial frame using full rotation matrix
        R = self._rotation_matrix()
        thrust_inertial = R @ thrust_body

        # Acceleration = thrust/mass + gravity + drag/mass
        gravity_ned = np.array([0.0, 0.0, GRAVITY])  # NED: +Z is down
        accel = thrust_inertial / self.cfg.mass + gravity_ned + \
            self.drag_force / self.cfg.mass

        # Integrate velocity and position
        self.velocity += accel * dt
        self.position += self.velocity * dt

        # ━━━ Step 11: Enforce constraints ━━━
        # Speed limits
        horiz_speed = np.linalg.norm(self.velocity[:2])
        if horiz_speed > self.cfg.max_speed:
            self.velocity[:2] *= self.cfg.max_speed / horiz_speed
        self.velocity[2] = np.clip(self.velocity[2],
                                   -self.cfg.max_climb_rate,
                                   self.cfg.max_climb_rate)

        # Minimum altitude floor (5m AGL) — prevents ground collision
        MIN_ALT = 5.0  # meters AGL
        current_alt = -self.position[2]
        if current_alt < MIN_ALT:
            # Force climb: override vertical velocity
            climb_urgency = max(0, (MIN_ALT - current_alt) / MIN_ALT)
            self.velocity[2] = min(self.velocity[2],
                                   -self.cfg.max_climb_rate * climb_urgency)
            # Dampen aggressive attitudes near ground
            self.roll *= (1.0 - 0.5 * climb_urgency)
            self.pitch *= (1.0 - 0.5 * climb_urgency)

        # Ground constraint (hard floor at z=0)
        if self.position[2] > 0:
            self.position[2] = 0
            self.velocity[2] = min(self.velocity[2], 0)
            # Reset attitude on ground
            self.roll *= 0.9
            self.pitch *= 0.9
            self.p *= 0.5
            self.q *= 0.5

        # ━━━ Step 12: Update telemetry ━━━
        self.altitude = -self.position[2]
        self.speed = np.linalg.norm(self.velocity)

    def _get_body_velocity(self) -> np.ndarray:
        """Get velocity in body frame."""
        R = self._rotation_matrix()
        return R.T @ self.velocity

    def _rotation_matrix(self) -> np.ndarray:
        """
        Full 3D rotation matrix (ZYX Euler: yaw → pitch → roll).
        Transforms body frame → inertial frame.
        """
        cr, sr = np.cos(self.roll), np.sin(self.roll)
        cp, sp = np.cos(self.pitch), np.sin(self.pitch)
        cy, sy = np.cos(self.yaw), np.sin(self.yaw)

        return np.array([
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp,     cp * sr,                cp * cr               ]
        ])

    @property
    def distance_from_home(self) -> float:
        """Distance from launch position."""
        return np.linalg.norm(self.position[:2] - self.home_position[:2])

    @property
    def yaw_rate(self) -> float:
        """Current yaw rate (for compatibility with old DroneDynamics)."""
        return self.r

    def get_body_frame_relative(self, target_pos: np.ndarray) -> np.ndarray:
        """
        Get target position relative to this drone in body frame.
        Accounts for full 3D rotation (roll, pitch, yaw).

        Args:
            target_pos: [x, y, z] of target in NED inertial frame

        Returns:
            [fwd, right, down] in body frame
        """
        rel_inertial = target_pos - self.position
        R = self._rotation_matrix()
        return R.T @ rel_inertial

    def get_motor_rpms(self) -> np.ndarray:
        """
        Estimate motor RPMs from thrust (for visualization / logging).
        Simplified: RPM ∝ sqrt(thrust), assuming T = kT * omega²
        """
        kT = 1e-5  # typical thrust coefficient
        rpms = np.sqrt(np.maximum(self.motor_thrusts, 0.0) / kT)
        return rpms

    def get_state_vector(self) -> np.ndarray:
        """Full 12-element state vector for logging."""
        return np.array([
            self.position[0], self.position[1], self.position[2],
            self.velocity[0], self.velocity[1], self.velocity[2],
            self.roll, self.pitch, self.yaw,
            self.p, self.q, self.r
        ])

    def summary(self) -> str:
        """Human-readable state summary."""
        return (
            f"Pos: [{self.position[0]:.1f}, {self.position[1]:.1f}, "
            f"alt={self.altitude:.1f}m] "
            f"Vel: {self.speed:.1f}m/s "
            f"Att: [R={np.degrees(self.roll):.1f}°, "
            f"P={np.degrees(self.pitch):.1f}°, "
            f"Y={np.degrees(self.yaw):.1f}°] "
            f"Thrust: {self.total_thrust:.1f}N "
            f"Motors: [{', '.join(f'{t:.1f}' for t in self.motor_thrusts)}]"
        )
