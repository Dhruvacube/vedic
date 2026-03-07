"""
Core math utilities for the autonomous drone dogfight simulation.
Coordinate transforms, angle wrapping, rotation matrices, and vector operations.
"""

import numpy as np


def wrap_angle(angle: float) -> float:
    """Wrap angle to [-pi, pi] range."""
    return (angle + np.pi) % (2 * np.pi) - np.pi


def wrap_angle_deg(angle: float) -> float:
    """Wrap angle to [-180, 180] range."""
    return (angle + 180) % 360 - 180


def rotation_matrix_z(yaw: float) -> np.ndarray:
    """
    3x3 rotation matrix about Z-axis (yaw).
    Converts from body frame to inertial frame.
    """
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([
        [c, -s, 0],
        [s,  c, 0],
        [0,  0, 1]
    ])


def rotation_matrix_y(pitch: float) -> np.ndarray:
    """3x3 rotation matrix about Y-axis (pitch)."""
    c, s = np.cos(pitch), np.sin(pitch)
    return np.array([
        [ c, 0, s],
        [ 0, 1, 0],
        [-s, 0, c]
    ])


def rotation_matrix_x(roll: float) -> np.ndarray:
    """3x3 rotation matrix about X-axis (roll)."""
    c, s = np.cos(roll), np.sin(roll)
    return np.array([
        [1, 0,  0],
        [0, c, -s],
        [0, s,  c]
    ])


def euler_to_rotation_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """
    Full rotation matrix from Euler angles (ZYX convention).
    Body frame -> Inertial frame.
    """
    return rotation_matrix_z(yaw) @ rotation_matrix_y(pitch) @ rotation_matrix_x(roll)


def body_to_inertial(velocity_body: np.ndarray, yaw: float) -> np.ndarray:
    """
    Transform velocity from body frame (forward, right, down) to
    inertial frame (North, East, Down) using yaw rotation.
    """
    R = rotation_matrix_z(yaw)
    return R @ velocity_body


def inertial_to_body(velocity_inertial: np.ndarray, yaw: float) -> np.ndarray:
    """
    Transform velocity from inertial frame (NED) to body frame.
    """
    R = rotation_matrix_z(yaw)
    return R.T @ velocity_inertial


def compute_los_angle(pursuer_pos: np.ndarray, target_pos: np.ndarray) -> float:
    """
    Compute Line-of-Sight (LOS) angle in the horizontal plane.
    Returns angle in radians from North (positive clockwise = East).
    """
    delta = target_pos - pursuer_pos
    return np.arctan2(delta[1], delta[0])  # atan2(East, North)


def compute_los_elevation(pursuer_pos: np.ndarray, target_pos: np.ndarray) -> float:
    """
    Compute LOS elevation angle.
    Positive = target is above pursuer (NED: negative Z is up).
    """
    delta = target_pos - pursuer_pos
    horizontal_range = np.sqrt(delta[0]**2 + delta[1]**2)
    # In NED, negative Z means higher altitude
    return np.arctan2(-delta[2], horizontal_range)


def compute_range(pursuer_pos: np.ndarray, target_pos: np.ndarray) -> float:
    """Compute 3D Euclidean distance between pursuer and target."""
    return np.linalg.norm(target_pos - pursuer_pos)


def compute_closing_velocity(
    pursuer_pos: np.ndarray, pursuer_vel: np.ndarray,
    target_pos: np.ndarray, target_vel: np.ndarray
) -> float:
    """
    Compute closing velocity (rate of range decrease).
    Positive value means range is decreasing (approaching).
    """
    rel_pos = target_pos - pursuer_pos
    rel_vel = target_vel - pursuer_vel
    rng = np.linalg.norm(rel_pos)
    if rng < 1e-6:
        return 0.0
    # Closing velocity = negative of range rate
    range_rate = np.dot(rel_pos, rel_vel) / rng
    return -range_rate


def compute_los_rate(
    pursuer_pos: np.ndarray, pursuer_vel: np.ndarray,
    target_pos: np.ndarray, target_vel: np.ndarray
) -> tuple:
    """
    Compute the rate of change of the LOS angle (lambda_dot) in azimuth and elevation.
    Returns (azimuth_rate, elevation_rate) in rad/s.
    """
    rel_pos = target_pos - pursuer_pos
    rel_vel = target_vel - pursuer_vel
    
    # Horizontal plane LOS rate
    rx, ry = rel_pos[0], rel_pos[1]
    vx, vy = rel_vel[0], rel_vel[1]
    r_horiz_sq = rx**2 + ry**2
    
    if r_horiz_sq < 1e-6:
        return 0.0, 0.0
    
    # d/dt(atan2(ry, rx)) = (rx*vy - ry*vx) / (rx^2 + ry^2)
    los_rate_az = (rx * vy - ry * vx) / r_horiz_sq
    
    # Elevation LOS rate
    r_horiz = np.sqrt(r_horiz_sq)
    rz = -rel_pos[2]  # Convert NED to up
    vz = -rel_vel[2]
    r_sq = r_horiz_sq + rz**2
    
    if r_sq < 1e-6:
        return los_rate_az, 0.0
    
    # d/dt(atan2(rz, r_horiz))
    r_horiz_dot = (rx * vx + ry * vy) / r_horiz if r_horiz > 1e-6 else 0.0
    los_rate_el = (r_horiz * vz - rz * r_horiz_dot) / r_sq
    
    return los_rate_az, los_rate_el


def clamp(value: float, min_val: float, max_val: float) -> float:
    """Clamp a value between min and max."""
    return max(min_val, min(max_val, value))
