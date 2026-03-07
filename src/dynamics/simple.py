"""
Simplified drone dynamics simulator.

Models a quadrotor as a point mass with velocity control
(simulating what the Pixhawk flight controller provides).
Includes basic drag, velocity limits, and yaw dynamics.

The high-fidelity inner loop (attitude stabilization, motor mixing)
is abstracted away - we assume the Pixhawk handles that perfectly.
We model the "outer loop" dynamics relevant to the dogfight.
"""

import numpy as np
from ..utils import wrap_angle, body_to_inertial
from .. import defaults as D


class DroneDynamics:
    """
    Simplified 3DOF drone dynamics (position + yaw).
    
    The drone responds to velocity commands [vx, vy, vz] in body frame
    and yaw rate commands. A first-order lag simulates the Pixhawk's 
    inner loop response time.
    """
    
    def __init__(self, 
                 initial_pos: np.ndarray = None,
                 initial_yaw: float = 0.0,
                 max_speed: float = D.BLUE_MAX_SPEED,
                 max_climb_rate: float = D.BLUE_MAX_CLIMB,
                 max_yaw_rate: float = D.BLUE_MAX_YAW_RATE,
                 response_time: float = D.BLUE_RESPONSE_TIME,
                 drag_coefficient: float = D.BLUE_DRAG_COEFFICIENT):
        """
        Args:
            initial_pos: [x, y, z] in NED (z negative = altitude)
            initial_yaw: Initial heading in radians
            max_speed: Maximum horizontal speed (m/s)
            max_climb_rate: Maximum vertical speed (m/s)
            max_yaw_rate: Maximum yaw rate (rad/s)
            response_time: First-order lag time constant (s)
            drag_coefficient: Aerodynamic drag factor
        """
        # State
        self.position = initial_pos if initial_pos is not None else np.array([0.0, 0.0, -20.0])
        self.velocity = np.zeros(3)  # NED inertial frame
        self.yaw = initial_yaw
        self.yaw_rate = 0.0
        
        # Limits
        self.max_speed = max_speed
        self.max_climb_rate = max_climb_rate
        self.max_yaw_rate = max_yaw_rate
        
        # Dynamics parameters
        self.tau = response_time  # Time constant for velocity lag
        self.drag = drag_coefficient
        
        # Telemetry
        self.altitude = -self.position[2]  # AGL (positive up)
        self.speed = 0.0
        self.home_position = self.position.copy()
    
    def update(self, dt: float, cmd_vx: float, cmd_vy: float, cmd_vz: float,
               cmd_yaw_rate: float):
        """
        Update drone state given body-frame velocity commands.
        
        Args:
            dt: Time step (seconds)
            cmd_vx: Forward velocity command (m/s, body frame)
            cmd_vy: Lateral velocity command (m/s, body frame)
            cmd_vz: Vertical velocity command (m/s, body frame positive=down)
            cmd_yaw_rate: Yaw rate command (rad/s)
        """
        # Clamp commands
        cmd_vx = np.clip(cmd_vx, -self.max_speed, self.max_speed)
        cmd_vy = np.clip(cmd_vy, -self.max_speed, self.max_speed)
        cmd_vz = np.clip(cmd_vz, -self.max_climb_rate, self.max_climb_rate)
        cmd_yaw_rate = np.clip(cmd_yaw_rate, -self.max_yaw_rate, self.max_yaw_rate)
        
        # Convert body-frame velocity command to inertial frame
        cmd_body = np.array([cmd_vx, cmd_vy, cmd_vz])
        cmd_inertial = body_to_inertial(cmd_body, self.yaw)
        
        # First-order lag (models Pixhawk inner loop response)
        # v_dot = (v_cmd - v) / tau - drag * v
        alpha = dt / (self.tau + dt)  # Discrete-time filter coefficient
        self.velocity = self.velocity * (1 - alpha) + cmd_inertial * alpha
        
        # Apply drag
        self.velocity *= (1.0 - self.drag * dt)
        
        # Enforce speed limits in inertial frame
        horiz_speed = np.linalg.norm(self.velocity[:2])
        if horiz_speed > self.max_speed:
            self.velocity[:2] *= self.max_speed / horiz_speed
        self.velocity[2] = np.clip(self.velocity[2], -self.max_climb_rate, self.max_climb_rate)
        
        # Update position
        self.position += self.velocity * dt
        
        # Minimum altitude floor (5m AGL) — prevents ground collision
        MIN_ALT = 5.0
        current_alt = -self.position[2]
        if current_alt < MIN_ALT and self.position[2] < 0:  # only when airborne
            climb_urgency = max(0, (MIN_ALT - current_alt) / MIN_ALT)
            self.velocity[2] = min(self.velocity[2],
                                   -self.max_climb_rate * climb_urgency)

        # Ground constraint (don't go below ground in NED)
        if self.position[2] > 0:
            self.position[2] = 0
            self.velocity[2] = min(self.velocity[2], 0)
        
        # Update yaw with lag
        self.yaw_rate = self.yaw_rate * (1 - alpha) + cmd_yaw_rate * alpha
        self.yaw += self.yaw_rate * dt
        self.yaw = wrap_angle(self.yaw)
        
        # Update telemetry
        self.altitude = -self.position[2]
        self.speed = np.linalg.norm(self.velocity)
    
    @property
    def distance_from_home(self) -> float:
        """Distance from launch position."""
        return np.linalg.norm(self.position[:2] - self.home_position[:2])
    
    def get_body_frame_relative(self, target_pos: np.ndarray) -> np.ndarray:
        """
        Get target position relative to this drone in body frame.
        Used for camera projection.
        
        Args:
            target_pos: [x, y, z] of target in NED inertial frame
            
        Returns:
            [fwd, right, down] in body frame
        """
        # Relative position in inertial frame
        rel_inertial = target_pos - self.position
        
        # Rotate to body frame
        c, s = np.cos(self.yaw), np.sin(self.yaw)
        fwd = c * rel_inertial[0] + s * rel_inertial[1]
        right = -s * rel_inertial[0] + c * rel_inertial[1]
        down = rel_inertial[2]
        
        return np.array([fwd, right, down])


class TargetDrone:
    """
    Simulated adversary drone flying evasive maneuvers.
    
    Supports multiple flight patterns:
    - figure8: Figure-8 pattern (standard test, Sec 8.1)
    - circle: Circular orbit
    - random: Random walk with direction changes
    - straight: Straight line (easy target)
    """
    
    def __init__(self, 
                 initial_pos: np.ndarray = None,
                 pattern: str = 'figure8',
                 speed: float = 6.0,
                 pattern_radius: float = 40.0,
                 altitude: float = 20.0):
        """
        Args:
            initial_pos: Starting position [x, y, z] NED
            pattern: Flight pattern type
            speed: Target speed (m/s)
            pattern_radius: Size of maneuver pattern (m)
            altitude: Flight altitude AGL
        """
        self.pattern = pattern
        self.speed = speed
        self.radius = pattern_radius
        self.altitude = altitude
        
        if initial_pos is not None:
            self.position = initial_pos.copy()
        else:
            self.position = np.array([80.0, 0.0, -altitude])
        
        self.velocity = np.zeros(3)
        self.time = 0.0
        self._yaw = 0.0  # heading derived from velocity
        self._center = self.position[:2].copy()  # Center for circular/figure8 patterns
        
        # For random walk
        self._rng_direction = np.random.rand() * 2 * np.pi
        self._rng_change_interval = 3.0
        self._rng_timer = 0.0
    
    def update(self, dt: float):
        """
        Update target position based on its flight pattern.
        
        Args:
            dt: Time step (seconds)
        """
        self.time += dt
        
        if self.pattern == 'figure8':
            self._fly_figure8(dt)
        elif self.pattern == 'circle':
            self._fly_circle(dt)
        elif self.pattern == 'random':
            self._fly_random(dt)
        elif self.pattern == 'straight':
            self._fly_straight(dt)
        elif self.pattern == 'evasive':
            self._fly_evasive(dt)

        # Update heading from velocity vector
        horiz_speed = np.linalg.norm(self.velocity[:2])
        if horiz_speed > 0.1:
            self._yaw = np.arctan2(self.velocity[1], self.velocity[0])

    @property
    def yaw(self) -> float:
        """Current heading derived from velocity vector."""
        return self._yaw
    
    def _fly_figure8(self, dt: float):
        """Figure-8 pattern (Sec 8.1: standard Red Team test pattern)."""
        omega = self.speed / self.radius
        t = self.time
        
        target_x = self._center[0] + self.radius * np.sin(omega * t)
        target_y = self._center[1] + self.radius * np.sin(omega * t) * np.cos(omega * t)
        
        new_pos = np.array([target_x, target_y, -self.altitude])
        self.velocity = (new_pos - self.position) / dt if dt > 0 else np.zeros(3)
        self.position = new_pos
    
    def _fly_circle(self, dt: float):
        """Circular orbit pattern."""
        omega = self.speed / self.radius
        t = self.time
        
        target_x = self._center[0] + self.radius * np.cos(omega * t)
        target_y = self._center[1] + self.radius * np.sin(omega * t)
        
        new_pos = np.array([target_x, target_y, -self.altitude])
        self.velocity = (new_pos - self.position) / dt if dt > 0 else np.zeros(3)
        self.position = new_pos
    
    def _fly_random(self, dt: float):
        """Random walk with periodic direction changes."""
        self._rng_timer += dt
        
        if self._rng_timer > self._rng_change_interval:
            self._rng_direction += (np.random.rand() - 0.5) * np.pi
            self._rng_timer = 0.0
        
        vx = self.speed * np.cos(self._rng_direction)
        vy = self.speed * np.sin(self._rng_direction)
        
        self.velocity = np.array([vx, vy, 0.0])
        self.position += self.velocity * dt
        self.position[2] = -self.altitude
    
    def _fly_straight(self, dt: float):
        """Straight line flight."""
        if np.linalg.norm(self.velocity) < 0.1:
            self.velocity = np.array([self.speed, 0.0, 0.0])
        
        self.position += self.velocity * dt
        self.position[2] = -self.altitude
    
    def _fly_evasive(self, dt: float):
        """Aggressive evasive maneuvers - rapid direction changes."""
        omega = self.speed / (self.radius * 0.5)  # Tighter turns
        t = self.time
        
        # Chaotic pattern: mix of frequencies
        target_x = self._center[0] + self.radius * np.sin(omega * t) + \
                   self.radius * 0.3 * np.sin(3.7 * omega * t)
        target_y = self._center[1] + self.radius * np.cos(1.3 * omega * t) + \
                   self.radius * 0.2 * np.cos(2.1 * omega * t)
        
        # Add altitude variation
        alt_var = self.altitude + 3.0 * np.sin(0.5 * omega * t)
        
        new_pos = np.array([target_x, target_y, -alt_var])
        self.velocity = (new_pos - self.position) / dt if dt > 0 else np.zeros(3)
        self.position = new_pos
