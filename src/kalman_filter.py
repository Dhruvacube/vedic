"""
Kalman Filter for target state estimation.

Tracks target position and velocity in 3D (NED frame).
Provides smooth state estimates from noisy visual detections,
and allows short-term "coasting" when the target is temporarily lost.

Reference: Section 3.3 of the research document.
"""

import numpy as np


class KalmanFilter3D:
    """
    Linear Kalman Filter for 3D target tracking.
    
    State vector: [x, y, z, vx, vy, vz]^T  (position + velocity in NED)
    Measurement:  [x, y, z]^T               (position from vision)
    
    Uses constant-velocity model for prediction.
    """
    
    def __init__(self, dt: float = 0.05, 
                 process_noise: float = 2.0, 
                 measurement_noise: float = 5.0):
        """
        Args:
            dt: Time step (seconds). Default 0.05 = 20Hz loop.
            process_noise: Process noise standard deviation (m/s^2).
                          Higher = trusts measurements more (target maneuvering).
            measurement_noise: Measurement noise standard deviation (m).
                              Higher = trusts model more (noisy sensor).
        """
        self.dt = dt
        self.n_states = 6
        self.n_meas = 3
        
        # State vector: [x, y, z, vx, vy, vz]
        self.x = np.zeros(self.n_states)
        
        # State covariance matrix (initial uncertainty)
        self.P = np.eye(self.n_states) * 100.0
        
        # State transition matrix (constant velocity model)
        # x_new = x + vx*dt, y_new = y + vy*dt, etc.
        self.F = np.eye(self.n_states)
        self.F[0, 3] = dt
        self.F[1, 4] = dt
        self.F[2, 5] = dt
        
        # Process noise covariance
        # Models acceleration uncertainty
        q = process_noise
        G = np.array([
            [0.5 * dt**2, 0, 0],
            [0, 0.5 * dt**2, 0],
            [0, 0, 0.5 * dt**2],
            [dt, 0, 0],
            [0, dt, 0],
            [0, 0, dt]
        ])
        self.Q = G @ (np.eye(3) * q**2) @ G.T
        
        # Measurement matrix (we observe position only)
        self.H = np.zeros((self.n_meas, self.n_states))
        self.H[0, 0] = 1  # measure x
        self.H[1, 1] = 1  # measure y
        self.H[2, 2] = 1  # measure z
        
        # Measurement noise covariance
        r = measurement_noise
        self.R = np.eye(self.n_meas) * r**2
        
        self.initialized = False
        self.coast_time = 0.0  # Time since last measurement
        self.max_coast_time = 3.0  # Max seconds to coast without measurement
    
    def initialize(self, position: np.ndarray):
        """Initialize the filter with a first measurement."""
        self.x[:3] = position
        self.x[3:] = 0.0  # Assume zero initial velocity
        self.P = np.eye(self.n_states) * 100.0
        self.P[:3, :3] = np.eye(3) * 10.0  # Lower position uncertainty
        self.initialized = True
        self.coast_time = 0.0
    
    def predict(self, dt: float = None):
        """
        Predict step: propagate state forward using constant-velocity model.
        
        Args:
            dt: Optional override for time step.
        """
        if dt is not None and dt != self.dt:
            F = np.eye(self.n_states)
            F[0, 3] = dt
            F[1, 4] = dt
            F[2, 5] = dt
        else:
            F = self.F
            dt = self.dt
        
        # State prediction
        self.x = F @ self.x
        
        # Covariance prediction
        self.P = F @ self.P @ F.T + self.Q
        
        self.coast_time += dt
    
    def update(self, measurement: np.ndarray):
        """
        Update step: correct prediction with new measurement.
        
        Args:
            measurement: [x, y, z] position measurement from vision system.
        """
        if not self.initialized:
            self.initialize(measurement)
            return
        
        # Innovation (measurement residual)
        y = measurement - self.H @ self.x
        
        # Innovation covariance
        S = self.H @ self.P @ self.H.T + self.R
        
        # Kalman gain
        K = self.P @ self.H.T @ np.linalg.inv(S)
        
        # State update
        self.x = self.x + K @ y
        
        # Covariance update (Joseph form for numerical stability)
        I_KH = np.eye(self.n_states) - K @ self.H
        self.P = I_KH @ self.P @ I_KH.T + K @ self.R @ K.T
        
        self.coast_time = 0.0
    
    @property
    def position(self) -> np.ndarray:
        """Get estimated position [x, y, z]."""
        return self.x[:3].copy()
    
    @property
    def velocity(self) -> np.ndarray:
        """Get estimated velocity [vx, vy, vz]."""
        return self.x[3:].copy()
    
    @property
    def is_coasting(self) -> bool:
        """True if no measurement received recently."""
        return self.coast_time > 0.0
    
    @property
    def is_track_lost(self) -> bool:
        """True if coasting beyond max allowed time."""
        return self.coast_time > self.max_coast_time
    
    def get_predicted_position(self, t_ahead: float) -> np.ndarray:
        """
        Predict where the target will be t_ahead seconds from now.
        Useful for lead-angle computation.
        """
        pos = self.position
        vel = self.velocity
        return pos + vel * t_ahead
