"""
Centralized default parameters for the drone dogfight simulation.

ALL tunable constants live here. Every module imports from this file,
so you only need to change values in ONE place.
"""

import numpy as np

# ──────────────────────────────────────────────────
#  Blue Drone (Hunter) Dynamics
# ──────────────────────────────────────────────────
BLUE_MAX_SPEED = 20.0           # m/s
BLUE_MAX_CLIMB = 8.0            # m/s
BLUE_MAX_YAW_RATE = np.radians(180)  # rad/s
BLUE_RESPONSE_TIME = 0.10       # First-order lag τ (seconds)
BLUE_DRAG_COEFFICIENT = 0.02    # Aerodynamic drag factor

# ──────────────────────────────────────────────────
#  Red Drone (Target)
# ──────────────────────────────────────────────────
RED_SPEED = 6.0                 # m/s
PATTERN_RADIUS = 40.0           # m

# ──────────────────────────────────────────────────
#  Guidance (PN / APN)
# ──────────────────────────────────────────────────
NAV_CONSTANT = 5.0              # Navigation gain N (3-5 typical)
PURSUIT_SPEED = 15.0            # Base forward speed (m/s)
MAX_ACCEL = 15.0                # Max lateral acceleration (m/s²)
SPEED_CAP_MULTIPLIER = 2.0     # max_speed = pursuit_speed * this

# ──────────────────────────────────────────────────
#  FSM
# ──────────────────────────────────────────────────
TACTICAL_ALTITUDE = 20.0        # Takeoff target altitude (m)
SEARCH_YAW_RATE = np.radians(60)   # Search scan rate (rad/s)
TARGET_LOST_TIMEOUT = 1.0       # Seconds before TRACK→SEARCH
KILL_RADIUS = 10.0              # Intercept trigger distance (m) — accounts for proximity fuse
ENGAGE_DURATION = 5.0           # Seconds to sustain ENGAGE state
PERSISTENCE_FRAMES = 2          # Consecutive detections to confirm
GEOFENCE_RADIUS = 500.0         # Geofence (m)
MAX_ALTITUDE = 50.0             # Altitude ceiling (m)

# ──────────────────────────────────────────────────
#  Camera Model
# ──────────────────────────────────────────────────
CAMERA_FOV_H = 110.0            # Horizontal FOV (degrees)
CAMERA_MAX_RANGE = 500.0        # Max detection range (m)
CAMERA_MIN_PIXELS = 2           # Minimum bbox size for detection
CAMERA_IMAGE_WIDTH = 1280
CAMERA_IMAGE_HEIGHT = 720
CAMERA_PIXEL_NOISE = 3.0
CAMERA_DETECTION_PROB = 0.95

# ──────────────────────────────────────────────────
#  Visual Servoing (IBVS)
# ──────────────────────────────────────────────────
IBVS_PURSUIT_SPEED = 15.0       # Forward speed (m/s)
IBVS_MIN_SPEED = 5.0            # Minimum approach speed
IBVS_ENGAGE_RANGE = 5.0         # Kill zone (m)
IBVS_MAX_RANGE = 150.0          # Max tracking range
IBVS_YAW_KP = 2.5              # Yaw PID proportional gain
IBVS_YAW_KI = 0.05
IBVS_YAW_KD = 0.4
IBVS_YAW_LIMIT = np.radians(90)  # Max yaw rate (rad/s)

# ──────────────────────────────────────────────────
#  Fuzzy Logic Controller
# ──────────────────────────────────────────────────
FUZZY_MAX_SPEED = BLUE_MAX_SPEED   # Uses same max as dynamics
FUZZY_MAX_YAW_RATE = np.radians(90)  # ~1.57 rad/s

# ──────────────────────────────────────────────────
#  Omnidirectional Sensor (GPS-Denied radar/lidar)
# ──────────────────────────────────────────────────
SENSOR_RANGE = 200.0            # Max detection range (m)
SENSOR_NOISE_POS = 2.0          # Position noise std dev (m)
SENSOR_NOISE_VEL = 1.0          # Velocity noise std dev (m/s)

# ──────────────────────────────────────────────────
#  Simulation
# ──────────────────────────────────────────────────
SIM_DT = 0.05                   # 20 Hz loop rate
SIM_MAX_TIME = 90.0             # Max simulation time (s)

# ──────────────────────────────────────────────────
#  Engine / Airframe Physical Parameters
# ──────────────────────────────────────────────────
DRONE_MASS = 1.5                # kg
ARM_LENGTH = 0.25               # m (motor-to-center)
INERTIA_XX = 0.0347             # kg·m²
INERTIA_YY = 0.0347             # kg·m²
INERTIA_ZZ = 0.0617             # kg·m²
NUM_MOTORS = 4
MAX_THRUST_PER_MOTOR = 8.0      # N per motor
MOTOR_TAU = 0.05                # Motor spin-up time constant (s)
DRAG_CD = 0.47                  # Drag coefficient
FRONTAL_AREA = 0.04             # m²
AIR_DENSITY = 1.225             # kg/m³ (sea level ISA)
GRAVITY = 9.81                  # m/s²
MAX_TILT_ANGLE = np.radians(45) # Max roll/pitch (rad)
