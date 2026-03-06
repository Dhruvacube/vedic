"""
Monocular Camera Model and range estimation.

Uses the Pinhole Camera Model to estimate target range from 
bounding box size when the physical target size is known.

Reference: Section 3.1.1
    Range = (focal_length * physical_width) / bbox_width_pixels
"""

import numpy as np
from .utils import clamp
from . import defaults as D


class CameraModel:
    """
    Simulated monocular camera for the visual detection pipeline.
    
    Converts 3D world positions to 2D image coordinates and
    estimates range from bounding box size.
    """
    
    def __init__(self, 
                 image_width: int = D.CAMERA_IMAGE_WIDTH,
                 image_height: int = D.CAMERA_IMAGE_HEIGHT,
                 fov_horizontal: float = D.CAMERA_FOV_H,
                 target_physical_width: float = 1.0):
        """
        Args:
            image_width: Image width in pixels
            image_height: Image height in pixels
            fov_horizontal: Horizontal field of view in degrees
            target_physical_width: Known physical width of target in meters
                                   (1.0m typical for Group 1-2 UAS)
        """
        self.image_width = image_width
        self.image_height = image_height
        self.fov_h = np.radians(fov_horizontal)
        self.target_width = target_physical_width
        
        # Compute focal length in pixels from FOV
        # f = (image_width / 2) / tan(fov_h / 2)
        self.focal_length = (image_width / 2.0) / np.tan(self.fov_h / 2.0)
        
        # Vertical FOV (derived from aspect ratio)
        self.fov_v = 2 * np.arctan(
            (image_height / 2.0) / self.focal_length
        )
        
        # Image center
        self.cx = image_width / 2.0
        self.cy = image_height / 2.0
        
        # Detection noise parameters
        self.pixel_noise_std = D.CAMERA_PIXEL_NOISE
        self.detection_probability = D.CAMERA_DETECTION_PROB
        self.min_detection_pixels = D.CAMERA_MIN_PIXELS
        self.max_detection_range = D.CAMERA_MAX_RANGE
    
    def project_to_image(self, relative_pos_body: np.ndarray) -> dict:
        """
        Project a 3D point (in camera/body frame) to 2D image coordinates.
        
        Body frame convention: X=forward, Y=right, Z=down
        Image frame: u=right, v=down, origin at top-left
        
        Args:
            relative_pos_body: [x, y, z] position of target relative to
                             camera in body frame (forward, right, down)
        
        Returns:
            dict with keys:
                'visible': bool - whether target is in FOV
                'u', 'v': pixel coordinates of centroid
                'bbox_width': bounding box width in pixels
                'bbox_height': bounding box height in pixels
                'range_est': estimated range from bbox
                'err_x': normalized horizontal error [-1, 1]
                'err_y': normalized vertical error [-1, 1]
        """
        x, y, z = relative_pos_body
        
        result = {
            'visible': False,
            'u': 0, 'v': 0,
            'bbox_width': 0, 'bbox_height': 0,
            'range_est': 0,
            'err_x': 0, 'err_y': 0
        }
        
        # Target must be in front of camera
        if x < 1.0:
            return result
        
        # Project to image plane using pinhole model
        u = self.focal_length * (y / x) + self.cx
        v = self.focal_length * (z / x) + self.cy
        
        # Check if within image bounds (with some margin)
        margin = 20
        if not (-margin < u < self.image_width + margin and 
                -margin < v < self.image_height + margin):
            return result
        
        # Compute bounding box size
        true_range = np.sqrt(x**2 + y**2 + z**2)
        
        if true_range > self.max_detection_range:
            return result
        
        # Bounding box width in pixels: f * W_phys / range
        bbox_w = self.focal_length * self.target_width / true_range
        bbox_h = bbox_w * 0.8  # Assume roughly square target
        
        if bbox_w < self.min_detection_pixels:
            return result
        
        # Add measurement noise
        u_noisy = u + np.random.randn() * self.pixel_noise_std
        v_noisy = v + np.random.randn() * self.pixel_noise_std
        bbox_w_noisy = bbox_w + np.random.randn() * (self.pixel_noise_std * 0.5)
        bbox_w_noisy = max(bbox_w_noisy, self.min_detection_pixels)
        
        # Simulate detection probability (may miss occasionally)
        if np.random.rand() > self.detection_probability:
            return result
        
        # Normalized errors: [-1, 1] range
        # Positive err_x = target is right of center
        # Positive err_y = target is below center
        err_x = (u_noisy - self.cx) / (self.image_width / 2.0)
        err_y = (v_noisy - self.cy) / (self.image_height / 2.0)
        
        # Range estimation from bbox (Sec 3.1.1)
        # R = f * W_real / W_pixel
        range_est = self.focal_length * self.target_width / bbox_w_noisy
        
        result.update({
            'visible': True,
            'u': u_noisy,
            'v': v_noisy,
            'bbox_width': bbox_w_noisy,
            'bbox_height': bbox_h,
            'range_est': range_est,
            'err_x': clamp(err_x, -1.0, 1.0),
            'err_y': clamp(err_y, -1.0, 1.0),
            'true_range': true_range   # For logging/validation only
        })
        
        return result
