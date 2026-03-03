"""
PID Controller for drone guidance and control.

Converts guidance commands (errors) into smooth control outputs.
Supports anti-windup and output clamping.

Reference: Section 4.3 of the research document.
- P: Reacts to current error (snap to target, may oscillate)
- I: Corrects steady-state error (wind disturbance)
- D: Dampens motion, prevents overshoot
"""

import numpy as np


class PIDController:
    """
    Discrete PID controller with anti-windup and derivative filtering.
    
    u(t) = Kp * e(t) + Ki * integral(e) + Kd * de/dt
    """
    
    def __init__(self, kp: float, ki: float, kd: float,
                 output_min: float = -float('inf'),
                 output_max: float = float('inf'),
                 integral_limit: float = 10.0,
                 derivative_filter_coeff: float = 0.1):
        """
        Args:
            kp: Proportional gain
            ki: Integral gain
            kd: Derivative gain
            output_min: Minimum output value
            output_max: Maximum output value
            integral_limit: Anti-windup integral saturation limit
            derivative_filter_coeff: Low-pass filter for D-term (0=no filter, 1=full filter)
        """
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_min = output_min
        self.output_max = output_max
        self.integral_limit = integral_limit
        self.d_filter = derivative_filter_coeff
        
        # Internal state
        self._integral = 0.0
        self._prev_error = 0.0
        self._prev_derivative = 0.0
        self._first_call = True
    
    def compute(self, error: float, dt: float) -> float:
        """
        Compute PID output for the given error.
        
        Args:
            error: Current error signal (setpoint - measured)
            dt: Time step in seconds
            
        Returns:
            Control output
        """
        if dt <= 0:
            return 0.0
        
        # Proportional term
        p_term = self.kp * error
        
        # Integral term with anti-windup
        self._integral += error * dt
        self._integral = np.clip(self._integral, -self.integral_limit, self.integral_limit)
        i_term = self.ki * self._integral
        
        # Derivative term (with filtering to reduce noise amplification)
        if self._first_call:
            raw_derivative = 0.0
            self._first_call = False
        else:
            raw_derivative = (error - self._prev_error) / dt
        
        # Low-pass filter on derivative
        filtered_derivative = (
            self.d_filter * self._prev_derivative + 
            (1.0 - self.d_filter) * raw_derivative
        )
        d_term = self.kd * filtered_derivative
        
        self._prev_error = error
        self._prev_derivative = filtered_derivative
        
        # Total output
        output = p_term + i_term + d_term
        
        # Clamp output
        output = np.clip(output, self.output_min, self.output_max)
        
        return output
    
    def reset(self):
        """Reset internal state."""
        self._integral = 0.0
        self._prev_error = 0.0
        self._prev_derivative = 0.0
        self._first_call = True


class PIDControllerSet:
    """
    A set of PID controllers for multi-axis control.
    Manages yaw, altitude, and forward velocity channels.
    """
    
    def __init__(self):
        # Yaw axis: "Soft" tune for outer guidance loop (Sec 4.3)
        self.yaw = PIDController(
            kp=1.5, ki=0.05, kd=0.3,
            output_min=-np.radians(60),   # Max 60 deg/s yaw rate
            output_max=np.radians(60),
            derivative_filter_coeff=0.2   # Filter noise from vision
        )
        
        # Altitude axis (vertical velocity control)
        self.altitude = PIDController(
            kp=1.2, ki=0.1, kd=0.4,
            output_min=-5.0,   # Max 5 m/s descent
            output_max=5.0,    # Max 5 m/s climb
            derivative_filter_coeff=0.2
        )
        
        # Forward velocity (range-based)
        self.forward = PIDController(
            kp=0.8, ki=0.0, kd=0.2,
            output_min=0.0,    # No reverse
            output_max=15.0,   # Max 15 m/s forward
            derivative_filter_coeff=0.3
        )
    
    def reset_all(self):
        """Reset all PID controllers."""
        self.yaw.reset()
        self.altitude.reset()
        self.forward.reset()
