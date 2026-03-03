"""
Guidance Laws for autonomous drone intercept.

Implements:
  1. Pure Pursuit (PP) - simple baseline
  2. Proportional Navigation (PN) - primary guidance law
  3. Augmented PN (APN) - enhanced variant

Reference: Sections 4.1.1 and 4.1.2 of the research document.

Key equation (PN):
    a_cmd = N * V_c * lambda_dot
    
Where:
    N = Navigation constant (gain), typically 3-5 for UAVs
    V_c = Closing velocity
    lambda_dot = Rate of change of LOS angle
"""

import numpy as np
from .utils import (
    compute_los_angle, compute_los_elevation, compute_range,
    compute_closing_velocity, compute_los_rate, wrap_angle, clamp
)


class PurePursuitGuidance:
    """
    Pure Pursuit guidance law.
    
    Commands velocity vector to align directly with the LOS vector to target.
    Simple but inefficient - results in tail chase against crossing targets.
    Used as fallback when LOS rate data is unreliable.
    """
    
    def __init__(self, pursuit_speed: float = 10.0):
        """
        Args:
            pursuit_speed: Desired pursuit speed in m/s.
        """
        self.pursuit_speed = pursuit_speed
    
    def compute(self, pursuer_pos: np.ndarray, target_pos: np.ndarray) -> np.ndarray:
        """
        Compute velocity command pointing directly at target.
        
        Args:
            pursuer_pos: Pursuer position [x, y, z] in NED
            target_pos: Target position [x, y, z] in NED
            
        Returns:
            Velocity command [vx, vy, vz] in NED frame
        """
        delta = target_pos - pursuer_pos
        dist = np.linalg.norm(delta)
        
        if dist < 1e-6:
            return np.zeros(3)
        
        # Unit vector towards target, scaled by pursuit speed
        direction = delta / dist
        return direction * self.pursuit_speed


class ProportionalNavigation:
    """
    Proportional Navigation (PN) guidance law.
    
    The standard missile-guidance algorithm, adapted for UAV pursuit.
    
    Principle: "Constant Bearing, Decreasing Range" (CBDR)
    If the LOS angle to a target remains constant while range decreases,
    a collision is guaranteed.
    
    a_cmd = N * V_c * lambda_dot
    
    Where N is the navigation constant (3-5 for UAVs).
    """
    
    def __init__(self, nav_constant: float = 4.0, 
                 pursuit_speed: float = 12.0,
                 max_accel: float = 8.0):
        """
        Args:
            nav_constant: N, the navigation gain (3-5 typical for UAVs)
            pursuit_speed: Base forward speed in m/s
            max_accel: Maximum lateral acceleration in m/s^2
        """
        self.N = nav_constant
        self.pursuit_speed = pursuit_speed
        self.max_accel = max_accel
        
        # Previous LOS angles for rate computation
        self._prev_los_az = None
        self._prev_los_el = None
        self._prev_time = None
    
    def compute(self, pursuer_pos: np.ndarray, pursuer_vel: np.ndarray,
                target_pos: np.ndarray, target_vel: np.ndarray,
                dt: float) -> np.ndarray:
        """
        Compute PN acceleration command.
        
        Args:
            pursuer_pos: Pursuer position [x, y, z] NED
            pursuer_vel: Pursuer velocity [vx, vy, vz] NED
            target_pos: Target position [x, y, z] NED
            target_vel: Target velocity [vx, vy, vz] NED
            dt: Time step
            
        Returns:
            Velocity command [vx, vy, vz] in NED frame
        """
        # Compute LOS angles
        los_az = compute_los_angle(pursuer_pos, target_pos)
        los_el = compute_los_elevation(pursuer_pos, target_pos)
        
        # Compute LOS rates using analytical method
        los_rate_az, los_rate_el = compute_los_rate(
            pursuer_pos, pursuer_vel, target_pos, target_vel
        )
        
        # Closing velocity
        v_c = compute_closing_velocity(pursuer_pos, pursuer_vel, target_pos, target_vel)
        v_c = max(v_c, 1.0)  # Ensure positive closing velocity
        
        # PN acceleration commands: a_cmd = N * V_c * lambda_dot
        a_lateral = self.N * v_c * los_rate_az   # Horizontal plane
        a_vertical = self.N * v_c * los_rate_el  # Vertical plane
        
        # Clamp accelerations
        a_lateral = clamp(a_lateral, -self.max_accel, self.max_accel)
        a_vertical = clamp(a_vertical, -self.max_accel, self.max_accel)
        
        # Convert acceleration commands to velocity adjustments
        # Forward velocity along LOS direction
        vx_cmd = self.pursuit_speed * np.cos(los_az) - a_lateral * np.sin(los_az) * dt
        vy_cmd = self.pursuit_speed * np.sin(los_az) + a_lateral * np.cos(los_az) * dt
        vz_cmd = -a_vertical * dt  # NED: negative Z is up
        
        # Add base velocity in LOS direction for closing
        rng = compute_range(pursuer_pos, target_pos)
        
        # Adjust forward speed based on range (slow down near target)
        if rng < 10.0:
            speed_factor = max(0.5, rng / 10.0)
        else:
            speed_factor = 1.0
        
        vx_cmd *= speed_factor
        vy_cmd *= speed_factor
        
        # Overall speed limiting
        speed = np.sqrt(vx_cmd**2 + vy_cmd**2 + vz_cmd**2)
        max_speed = self.pursuit_speed * 1.5
        if speed > max_speed:
            scale = max_speed / speed
            vx_cmd *= scale
            vy_cmd *= scale
            vz_cmd *= scale
        
        return np.array([vx_cmd, vy_cmd, vz_cmd])
    
    def reset(self):
        """Reset internal state."""
        self._prev_los_az = None
        self._prev_los_el = None
        self._prev_time = None


class AugmentedProportionalNavigation(ProportionalNavigation):
    """
    Augmented Proportional Navigation (APN).
    
    Adds a term to account for target acceleration, improving performance
    against maneuvering targets.
    
    a_cmd = N * V_c * lambda_dot + (N/2) * a_target_normal
    """
    
    def __init__(self, nav_constant: float = 4.0,
                 pursuit_speed: float = 12.0,
                 max_accel: float = 10.0):
        super().__init__(nav_constant, pursuit_speed, max_accel)
        self._prev_target_vel = None
    
    def compute(self, pursuer_pos: np.ndarray, pursuer_vel: np.ndarray,
                target_pos: np.ndarray, target_vel: np.ndarray,
                dt: float) -> np.ndarray:
        """Compute APN command with target acceleration compensation."""
        # Base PN command
        vel_cmd = super().compute(
            pursuer_pos, pursuer_vel, target_pos, target_vel, dt
        )
        
        # Estimate target acceleration
        if self._prev_target_vel is not None and dt > 0:
            target_accel = (target_vel - self._prev_target_vel) / dt
            
            # Project acceleration normal to LOS
            los_vec = target_pos - pursuer_pos
            los_dist = np.linalg.norm(los_vec)
            if los_dist > 1e-6:
                los_unit = los_vec / los_dist
                # Normal component of target acceleration
                a_normal = target_accel - np.dot(target_accel, los_unit) * los_unit
                
                # APN augmentation term: (N/2) * a_target_normal * dt
                vel_cmd += (self.N / 2.0) * a_normal * dt
        
        self._prev_target_vel = target_vel.copy()
        return vel_cmd
    
    def reset(self):
        super().reset()
        self._prev_target_vel = None
