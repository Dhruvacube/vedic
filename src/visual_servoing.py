"""
Image-Based Visual Servoing (IBVS) Controller.

Bridges the camera image errors and the guidance/PID system.
Operates directly in the 2D image plane to generate velocity commands.

Reference: Section 4.2
- err_x (horizontal) -> yaw rate command
- err_y (vertical) -> altitude velocity command
- bbox size (range) -> forward velocity command

Uses "Look-and-Move" architecture: decoupled PID on each axis.
"""

import numpy as np
from .pid_controller import PIDController
from .utils import clamp


class VisualServoController:
    """
    IBVS controller for drone target tracking.
    
    Converts visual errors (from camera) into body-frame velocity commands
    suitable for sending via MAVLink SET_POSITION_TARGET_LOCAL_NED.
    """
    
    def __init__(self):
        # Yaw axis PID: err_x -> yaw_rate (rad/s)
        self.pid_yaw = PIDController(
            kp=1.8, ki=0.05, kd=0.4,
            output_min=-np.radians(60),
            output_max=np.radians(60),
            derivative_filter_coeff=0.2
        )
        
        # Altitude axis PID: err_y -> vz (m/s)
        # Note: In NED, negative vz = climb
        self.pid_alt = PIDController(
            kp=2.0, ki=0.1, kd=0.5,
            output_min=-4.0,
            output_max=4.0,
            derivative_filter_coeff=0.2
        )
        
        # Forward velocity: based on range estimate
        self.pursuit_speed = 10.0       # Base forward speed (m/s)
        self.min_speed = 2.0            # Minimum approach speed
        self.engage_range = 5.0         # Kill radius (meters)
        self.max_range = 150.0          # Max tracking range
        self.desired_range = 3.0        # Desired intercept range
    
    def compute(self, detection: dict, dt: float) -> dict:
        """
        Compute velocity commands from visual detection.
        
        Args:
            detection: Output from CameraModel.project_to_image()
                       Must contain 'err_x', 'err_y', 'range_est', 'visible'
            dt: Time step in seconds
            
        Returns:
            dict with keys:
                'vx': forward velocity (m/s, body frame)
                'vy': lateral velocity (m/s, body frame) 
                'vz': vertical velocity (m/s, NED: negative=up)
                'yaw_rate': yaw rate (rad/s)
                'in_range': bool, target within kill radius
        """
        if not detection['visible']:
            return {
                'vx': 0.0, 'vy': 0.0, 'vz': 0.0,
                'yaw_rate': 0.0, 'in_range': False
            }
        
        err_x = detection['err_x']
        err_y = detection['err_y']
        range_est = detection['range_est']
        
        # --- Yaw Control (Sec 4.2) ---
        # Target right of center -> positive err_x -> yaw right
        yaw_rate = self.pid_yaw.compute(err_x, dt)
        
        # --- Altitude Control (Sec 4.2) ---
        # Target below center -> positive err_y -> descend (positive vz in NED)
        vz = self.pid_alt.compute(err_y, dt)
        
        # --- Forward Velocity (Sec 4.2) ---
        # Speed scales with range: far = fast, close = slow/maintain
        if range_est > self.engage_range:
            # Scale speed: full speed at max_range, reduce as we approach
            range_ratio = clamp(range_est / self.max_range, 0.1, 1.0)
            vx = self.min_speed + (self.pursuit_speed - self.min_speed) * range_ratio
        else:
            # Within kill range: maintain closing speed for kinetic intercept
            vx = self.pursuit_speed * 0.8
        
        # Reduce forward speed if target is very off-center
        # (prioritize centering before pursuing)
        off_center = abs(err_x)
        if off_center > 0.5:
            vx *= (1.0 - 0.5 * off_center)
        
        # Lateral velocity is zero in IBVS (handled by yaw)
        vy = 0.0
        
        in_range = range_est < self.engage_range
        
        return {
            'vx': vx,
            'vy': vy,
            'vz': vz,
            'yaw_rate': yaw_rate,
            'in_range': in_range
        }
    
    def reset(self):
        """Reset all PID controllers."""
        self.pid_yaw.reset()
        self.pid_alt.reset()
