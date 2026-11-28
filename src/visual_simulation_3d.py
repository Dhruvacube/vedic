"""
3D Visual Drone Dogfight Simulation using PyOpenGL + Pygame.

Renders the Blue (defender) vs Red (target) engagement in full 3D with:
  - Wireframe quadrotor models with spinning rotors
  - Ground grid with compass rose
  - Semi-transparent geofence cylinder
  - 3D flight trails with gradient alpha
  - Line-of-sight and kill-radius sphere
  - 2D HUD overlay (altitude, speed, heading, range, FSM state)
  - Orbit / chase camera

Controls:
  Mouse drag    Orbit camera
  Scroll        Zoom in/out
  C             Toggle chase / orbit camera
  SPACE         Pause / Resume
  F             Toggle Fuzzy / PN guidance
  +/-           Speed up / slow down
  R             Restart
  G             Toggle grid
  T             Toggle trails
  ESC           Quit
"""

import sys
import os
import math
import numpy as np
import pygame
from pygame.locals import *
from collections import deque

# OpenGL
from OpenGL.GL import *
from OpenGL.GLU import *

# Project imports
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from src.dynamics import DroneDynamics6DOF, TargetDrone
from src.engine_config import DroneConfig
from src.fsm import DogfightFSM, DroneState
from src.guidance_factory import (
    create_guidance_controller,
    create_sensor,
    normalize_algorithm_name,
)
from src.flight_logger import FlightLogger
from src import defaults as D
from src.utils import (compute_range, body_to_inertial, inertial_to_body,
                       wrap_angle, compute_closing_velocity, compute_los_angle)


# ═══════════════════════════════════════════════════
#  COLOR CONSTANTS (rgba floats for OpenGL)
# ═══════════════════════════════════════════════════
COL_BLUE      = (0.24, 0.55, 1.0, 1.0)
COL_BLUE_DIM  = (0.12, 0.27, 0.50, 0.5)
COL_RED       = (1.0, 0.27, 0.27, 1.0)
COL_RED_DIM   = (0.55, 0.14, 0.14, 0.5)
COL_GREEN     = (0.20, 0.86, 0.47, 1.0)
COL_AMBER     = (1.0, 0.75, 0.20, 1.0)
COL_CYAN      = (0.24, 0.90, 0.90, 1.0)
COL_MAGENTA   = (0.78, 0.31, 0.86, 1.0)
COL_WHITE     = (0.90, 0.92, 0.96, 1.0)
COL_GRID      = (0.14, 0.16, 0.22, 0.6)
COL_GRID_MAJ  = (0.20, 0.22, 0.29, 0.9)
COL_GEOFENCE  = (1.0, 0.78, 0.24, 0.15)
COL_KILL      = (1.0, 0.3, 0.3, 0.12)
COL_GROUND    = (0.04, 0.05, 0.08, 1.0)
COL_SKY_TOP   = (0.02, 0.03, 0.12, 1.0)
COL_SKY_BOT   = (0.08, 0.10, 0.18, 1.0)


class Camera3D:
    """Orbit / chase camera for the 3D scene."""

    def __init__(self):
        self.target = np.zeros(3)      # look-at point (NED world)
        self.distance = 80.0           # orbit radius
        self.azimuth = 45.0            # degrees
        self.elevation = 30.0          # degrees above horizon
        self.chase_mode = False
        self.min_dist = 5.0
        self.max_dist = 500.0

    def orbit(self, dx: float, dy: float):
        """Rotate camera around target."""
        self.azimuth += dx * 0.3
        self.elevation = max(5.0, min(85.0, self.elevation + dy * 0.3))

    def zoom(self, amount: float):
        """Zoom in/out."""
        self.distance *= (1.0 - amount * 0.1)
        self.distance = max(self.min_dist, min(self.max_dist, self.distance))

    def get_position(self) -> np.ndarray:
        """Camera position in world space (converted from NED to OpenGL Y-up)."""
        az = math.radians(self.azimuth)
        el = math.radians(self.elevation)
        x = self.distance * math.cos(el) * math.cos(az)
        z = self.distance * math.cos(el) * math.sin(az)
        y = self.distance * math.sin(el)
        # OpenGL Y-up: world NED → GL (East=X, Up=Y, South=Z)
        return np.array([
            self.target[1] + x,  # East
            -self.target[2] + y, # Up (NED z neg = altitude)
            -self.target[0] + z  # South (flip North)
        ])

    def apply(self):
        """Apply camera transform to OpenGL modelview matrix."""
        pos = self.get_position()
        # Target in GL coords
        tx = self.target[1]          # East
        ty = -self.target[2]         # Up
        tz = -self.target[0]         # South

        glMatrixMode(GL_MODELVIEW)
        glLoadIdentity()
        gluLookAt(pos[0], pos[1], pos[2],
                  tx, ty, tz,
                  0, 1, 0)


def _ned_to_gl(pos: np.ndarray) -> tuple:
    """Convert NED coordinates to OpenGL Y-up coordinates."""
    return (float(pos[1]), float(-pos[2]), float(-pos[0]))


class VisualDogfightSimulation3D:
    """
    PyOpenGL + Pygame 3D drone dogfight simulation.
    """

    def __init__(self, config: dict = None):
        cfg = config or {}

        # Display
        self.screen_w = cfg.get('screen_width', 1400)
        self.screen_h = cfg.get('screen_height', 900)
        self.fps = cfg.get('fps', 60)

        # Simulation timing
        self.dt = cfg.get('dt', 0.05)
        self.max_time = cfg.get('max_time', 120.0)
        self.time = 0.0
        self.sim_speed = 1.0
        self.paused = False
        self.use_fuzzy = cfg.get('use_fuzzy', True)
        self.show_grid = True
        self.show_trails = True

        # Drone configurations
        blue_config = cfg.get('blue_config', None)
        if isinstance(blue_config, dict):
            self.blue_cfg = DroneConfig.from_dict(blue_config)
        elif isinstance(blue_config, DroneConfig):
            self.blue_cfg = blue_config
        else:
            self.blue_cfg = DroneConfig.default_blue()

        # ── Blue Team (Defender) — 6DOF ──
        blue_start = np.array(cfg.get('blue_start', [0.0, 0.0, -2.0]))
        self.blue = DroneDynamics6DOF(
            config=self.blue_cfg,
            initial_pos=blue_start,
            initial_yaw=0.0
        )

        # ── Red Team (Target) — scripted ──
        red_start = np.array(cfg.get('red_start', [80.0, 30.0, -20.0]))
        self.red = TargetDrone(
            initial_pos=red_start,
            pattern=cfg.get('target_pattern', 'figure8'),
            speed=cfg.get('red_speed', 6.0),
            pattern_radius=cfg.get('pattern_radius', 40.0),
            altitude=cfg.get('target_altitude', 20.0)
        )

        # ── Subsystems (shared FSM + OmniSensor + modular VEDIC / VEDIC-X) ──
        self.algorithm = normalize_algorithm_name(cfg.get('algorithm', 'vedic_x'))
        self.target_pattern = cfg.get('target_pattern', 'figure8')
        self.red_speed_cfg = cfg.get('red_speed', 6.0)
        self.fsm = DogfightFSM(cfg.get('fsm_config', {}))
        self._controllers = {
            'vedic': create_guidance_controller('vedic', drone_cfg=self.blue_cfg),
            'vedic_x': create_guidance_controller('vedic_x', drone_cfg=self.blue_cfg),
        }
        self.vedic = self._controllers[self.algorithm]
        self.vedic_cfg = self.vedic.cfg
        self.sensor = create_sensor(self.algorithm, controller=self.vedic)
        self.use_fuzzy = (self.algorithm == 'vedic_x')

        # Geofence
        self.geofence_radius = cfg.get('geofence_radius', 200.0)

        # Trails
        self.trail_max = 3000
        self.blue_trail = deque(maxlen=self.trail_max)
        self.red_trail = deque(maxlen=self.trail_max)

        # State tracking
        self.intercept_achieved = False
        self.intercept_time = None
        self.min_range = float('inf')
        self._intercept_cooldown = 0.0

        # Flight logger
        self.logger = FlightLogger(
            mission_id=cfg.get('mission_id', None),
            output_dir=cfg.get('log_dir', None)
        )

        # Camera
        self.camera = Camera3D()

        # Mouse state for orbit
        self._mouse_dragging = False
        self._prev_mouse = (0, 0)

    # ──────────────────────────────────────────
    #  Simulation step (OODA loop)
    # ──────────────────────────────────────────

    def _step(self):
        """One OODA-loop iteration with 6DOF dynamics + VEDIC guidance."""

        # ── OBSERVE — Omnidirectional sensor (GPS-denied) ──
        det = self.sensor.detect(
            self.blue.position, self.blue.velocity,
            self.red.position, self.red.velocity, self.dt
        )

        # ── DECIDE (FSM) ──
        true_range = compute_range(self.blue.position, self.red.position)
        sensor_data = {
            'altitude': self.blue.altitude,
            'position': self.blue.position,
            'target_visible': det['detected'],
            'target_range': true_range,  # Always true range for kill check
            'target_confidence': det['confidence'],
            'battery_percent': 80.0,
            'distance_from_home': self.blue.distance_from_home,
            'arm_command': True,
        }
        action = self.fsm.update(self.dt, sensor_data)

        # ── ACT — Modular VEDIC / VEDIC-X controller ──
        if det['detected']:
            target_pos = det['target_pos']
            target_vel = det['target_vel']
        elif self.algorithm == 'vedic':
            target_pos = self.red.position
            target_vel = self.red.velocity
        else:
            target_pos = None
            target_vel = None

        vedic_cmd = self.vedic.compute(
            blue_pos=self.blue.position,
            blue_vel=self.blue.velocity,
            blue_yaw=self.blue.yaw,
            target_pos=target_pos,
            target_vel=target_vel,
            dt=self.dt,
            fsm_state=action['mode'],
            target_detected=det['detected'],
            sigma_pos=det.get('sigma_pos', None),
            home_pos=self.blue.home_position,
        )

        cmd_vx = vedic_cmd['vx']
        cmd_vy = vedic_cmd['vy']
        cmd_vz = vedic_cmd['vz']
        cmd_yaw = vedic_cmd['yaw_rate']

        # 6DOF dynamics update
        self.blue.update(self.dt, cmd_vx, cmd_vy, cmd_vz, cmd_yaw)
        self.red.update(self.dt, pursuer_pos=self.blue.position)

        # ── Record trails ──
        self.blue_trail.append(self.blue.position.copy())
        self.red_trail.append(self.red.position.copy())

        # ── Intercept check ──
        rng = compute_range(self.blue.position, self.red.position)
        if rng < self.min_range:
            self.min_range = rng

        if rng < self.fsm.kill_radius and self._intercept_cooldown <= 0.0:
            if not self.intercept_achieved:
                self.intercept_achieved = True
                self.intercept_time = self.time
            self._intercept_cooldown = 10.0
            self.logger.log_intercept(
                self.time, rng, self.blue.position, self.red.position
            )
        if self._intercept_cooldown > 0.0:
            self._intercept_cooldown -= self.dt

        # ── Logger ──
        closing = compute_closing_velocity(
            self.blue.position, self.blue.velocity,
            self.red.position, self.red.velocity
        )
        self.logger.log_tick(
            sim_time=self.time,
            blue_pos=self.blue.position, blue_vel=self.blue.velocity,
            blue_yaw=self.blue.yaw, blue_speed=self.blue.speed,
            blue_altitude=self.blue.altitude,
            red_pos=self.red.position, red_vel=self.red.velocity,
            rng=rng, fsm_state=self.fsm.state.name,
            guidance_mode=f'vedic_{vedic_cmd["mode"]}',
            cmd_vx=cmd_vx, cmd_vy=cmd_vy, cmd_vz=cmd_vz,
            cmd_yaw_rate=cmd_yaw,
            target_visible=det['detected'],
            target_range_est=det['range'],
            kalman_pos=target_pos if det['detected'] else None,
            closing_velocity=closing,
        )

        self.time += self.dt

    # ──────────────────────────────────────────
    #  OpenGL Drawing
    # ──────────────────────────────────────────

    def _draw_ground_grid(self):
        """Draw ground-plane grid at z=0."""
        spacing = 20.0
        extent = 300.0

        glBegin(GL_LINES)
        for i in np.arange(-extent, extent + spacing, spacing):
            if int(i) % 100 == 0:
                glColor4f(*COL_GRID_MAJ)
            else:
                glColor4f(*COL_GRID)
            # Lines along X (East in GL)
            glVertex3f(i, 0, -extent)
            glVertex3f(i, 0, extent)
            # Lines along Z (South in GL)
            glVertex3f(-extent, 0, i)
            glVertex3f(extent, 0, i)
        glEnd()

        # Compass arrows at origin
        glLineWidth(2.0)
        glBegin(GL_LINES)
        # North arrow (GL -Z)
        glColor4f(*COL_AMBER)
        glVertex3f(0, 0.1, 0)
        glVertex3f(0, 0.1, -15)
        # East arrow (GL +X)
        glColor4f(*COL_WHITE)
        glVertex3f(0, 0.1, 0)
        glVertex3f(15, 0.1, 0)
        glEnd()
        glLineWidth(1.0)

    def _draw_geofence(self):
        """Draw semi-transparent geofence cylinder."""
        glEnable(GL_BLEND)
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA)

        segments = 48
        r = self.geofence_radius
        h = 60.0  # height in meters

        # Vertical lines
        glBegin(GL_LINES)
        glColor4f(*COL_GEOFENCE)
        for i in range(segments):
            angle = 2 * math.pi * i / segments
            x = r * math.cos(angle)  # East (GL X)
            z = -r * math.sin(angle) # South (GL Z, flip for North)
            glVertex3f(x, 0, z)
            glVertex3f(x, h, z)
        glEnd()

        # Top and bottom rings
        for y_val in [0.0, h]:
            glBegin(GL_LINE_LOOP)
            glColor4f(COL_GEOFENCE[0], COL_GEOFENCE[1], COL_GEOFENCE[2], 0.4)
            for i in range(segments):
                angle = 2 * math.pi * i / segments
                x = r * math.cos(angle)
                z = -r * math.sin(angle)
                glVertex3f(x, y_val, z)
            glEnd()

        glDisable(GL_BLEND)

    def _draw_quadrotor(self, pos: np.ndarray, roll: float, pitch: float,
                        yaw: float, color: tuple, arm_len: float = 3.0,
                        motor_thrusts: np.ndarray = None):
        """
        Draw a wireframe quadrotor at the given pose.
        arm_len is visual scale (not physical arm_length).
        """
        gx, gy, gz = _ned_to_gl(pos)

        glPushMatrix()
        glTranslatef(gx, gy, gz)

        # Apply rotation: yaw → pitch → roll (NED to GL)
        glRotatef(-math.degrees(yaw), 0, 1, 0)    # yaw around Y(up)
        glRotatef(math.degrees(pitch), 1, 0, 0)    # pitch around X(East)
        glRotatef(-math.degrees(roll), 0, 0, 1)    # roll around Z(South)

        L = arm_len

        # Draw center body plate (diamond shape)
        glLineWidth(2.0)
        glColor4f(color[0]*0.8, color[1]*0.8, color[2]*0.8, 0.9)
        body_s = L * 0.35
        glBegin(GL_LINE_LOOP)
        glVertex3f(body_s, 0, 0)
        glVertex3f(0, 0, -body_s)
        glVertex3f(-body_s, 0, 0)
        glVertex3f(0, 0, body_s)
        glEnd()
        # Fill body plate
        glColor4f(color[0]*0.3, color[1]*0.3, color[2]*0.3, 0.4)
        glBegin(GL_QUADS)
        glVertex3f(body_s, 0, 0)
        glVertex3f(0, 0, -body_s)
        glVertex3f(-body_s, 0, 0)
        glVertex3f(0, 0, body_s)
        glEnd()

        # Draw 4 arms (thicker)
        glLineWidth(3.5)
        glBegin(GL_LINES)
        glColor4f(*color)
        # Arm endpoints for X-config (45° from body axes)
        arm_angles = [45, 135, 225, 315]
        for angle in arm_angles:
            rad = math.radians(angle)
            ex = L * math.cos(rad)  # these are in GL local frame
            ez = L * math.sin(rad)
            glVertex3f(0, 0, 0)
            glVertex3f(ex, 0, ez)
        glEnd()

        # Draw motor circles at arm tips
        rotor_r = L * 0.35
        for idx, angle in enumerate(arm_angles):
            rad = math.radians(angle)
            cx = L * math.cos(rad)
            cz = L * math.sin(rad)

            # Rotor disc color indicates thrust
            if motor_thrusts is not None and idx < len(motor_thrusts):
                intensity = min(1.0, motor_thrusts[idx] / 10.0)
                glColor4f(color[0] * 0.5 + intensity * 0.5,
                          color[1] * 0.5 + intensity * 0.5,
                          color[2] * 0.3 + intensity * 0.3, 0.8)
            else:
                glColor4f(*color)

            glBegin(GL_LINE_LOOP)
            for s in range(16):
                a = 2 * math.pi * s / 16
                glVertex3f(cx + rotor_r * math.cos(a),
                           0.1,
                           cz + rotor_r * math.sin(a))
            glEnd()

        # Draw heading indicator (nose line, bright)
        glLineWidth(3.5)
        glBegin(GL_LINES)
        glColor4f(min(1.0, color[0]*1.3), min(1.0, color[1]*1.3),
                  min(1.0, color[2]*1.3), 1.0)
        glVertex3f(0, 0.15, 0)
        glVertex3f(0, 0.15, -L * 1.5)  # Forward = -Z in GL (North)
        glEnd()

        # Center body marker (bigger)
        glPointSize(7.0)
        glBegin(GL_POINTS)
        glColor4f(*color)
        glVertex3f(0, 0.1, 0)
        glEnd()

        glLineWidth(1.0)
        glPopMatrix()

    def _draw_trails(self):
        """Draw 3D flight trails."""
        glEnable(GL_BLEND)
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA)
        glLineWidth(2.0)

        # Blue trail
        if len(self.blue_trail) > 1:
            glBegin(GL_LINE_STRIP)
            n = len(self.blue_trail)
            for i, pos in enumerate(self.blue_trail):
                alpha = 0.1 + 0.7 * (i / n)
                glColor4f(COL_BLUE[0], COL_BLUE[1], COL_BLUE[2], alpha)
                gx, gy, gz = _ned_to_gl(pos)
                glVertex3f(gx, gy, gz)
            glEnd()

        # Red trail
        if len(self.red_trail) > 1:
            glBegin(GL_LINE_STRIP)
            n = len(self.red_trail)
            for i, pos in enumerate(self.red_trail):
                alpha = 0.1 + 0.7 * (i / n)
                glColor4f(COL_RED[0], COL_RED[1], COL_RED[2], alpha)
                gx, gy, gz = _ned_to_gl(pos)
                glVertex3f(gx, gy, gz)
            glEnd()

        glLineWidth(1.0)
        glDisable(GL_BLEND)

    def _draw_los_line(self):
        """Draw dashed LOS line between drones."""
        p1 = _ned_to_gl(self.blue.position)
        p2 = _ned_to_gl(self.red.position)

        rng = compute_range(self.blue.position, self.red.position)
        if rng < self.fsm.kill_radius:
            color = COL_RED
        elif rng < 30:
            color = COL_AMBER
        else:
            color = (*COL_WHITE[:3], 0.4)

        glEnable(GL_LINE_STIPPLE)
        glLineStipple(2, 0xAAAA)
        glLineWidth(1.5)
        glBegin(GL_LINES)
        glColor4f(*color)
        glVertex3f(*p1)
        glVertex3f(*p2)
        glEnd()
        glDisable(GL_LINE_STIPPLE)
        glLineWidth(1.0)

    def _draw_kill_sphere(self):
        """Draw semi-transparent kill-radius sphere around blue."""
        gx, gy, gz = _ned_to_gl(self.blue.position)
        r = self.fsm.kill_radius

        glEnable(GL_BLEND)
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA)
        glColor4f(*COL_KILL)

        glPushMatrix()
        glTranslatef(gx, gy, gz)

        # Draw wireframe sphere
        slices, stacks = 16, 12
        for i in range(stacks):
            lat0 = math.pi * (-0.5 + float(i) / stacks)
            lat1 = math.pi * (-0.5 + float(i + 1) / stacks)

            glBegin(GL_LINE_LOOP)
            for j in range(slices):
                lng = 2 * math.pi * float(j) / slices
                x = r * math.cos(lat0) * math.cos(lng)
                y = r * math.sin(lat0)
                z = r * math.cos(lat0) * math.sin(lng)
                glVertex3f(x, y, z)
            glEnd()

        glPopMatrix()
        glDisable(GL_BLEND)

    def _draw_intercept_flash(self):
        """Draw expanding flash sphere on intercept."""
        if self.intercept_achieved and self.intercept_time is not None:
            elapsed = self.time - self.intercept_time
            if elapsed < 2.0:
                alpha = max(0.0, 0.6 * (1.0 - elapsed / 2.0))
                radius = 3.0 + elapsed * 15.0
                gx, gy, gz = _ned_to_gl(self.red.position)

                glEnable(GL_BLEND)
                glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA)
                glColor4f(1.0, 1.0, 0.4, alpha)

                glPushMatrix()
                glTranslatef(gx, gy, gz)
                quad = gluNewQuadric()
                gluSphere(quad, radius, 12, 8)
                gluDeleteQuadric(quad)
                glPopMatrix()

                glDisable(GL_BLEND)

    def _draw_home_marker(self):
        """Draw home/launch position marker."""
        glLineWidth(2.0)
        glBegin(GL_LINES)
        glColor4f(*COL_GREEN)
        # Cross at origin
        glVertex3f(-2, 0.2, 0); glVertex3f(2, 0.2, 0)
        glVertex3f(0, 0.2, -2); glVertex3f(0, 0.2, 2)
        # Vertical pole
        glVertex3f(0, 0, 0); glVertex3f(0, 3, 0)
        glEnd()
        glLineWidth(1.0)

    def _draw_altitude_lines(self):
        """Draw thin vertical lines from each drone to ground."""
        glEnable(GL_LINE_STIPPLE)
        glLineStipple(1, 0xCCCC)

        # Blue
        gx, gy, gz = _ned_to_gl(self.blue.position)
        glBegin(GL_LINES)
        glColor4f(COL_BLUE[0], COL_BLUE[1], COL_BLUE[2], 0.3)
        glVertex3f(gx, gy, gz)
        glVertex3f(gx, 0, gz)
        glEnd()

        # Red
        gx, gy, gz = _ned_to_gl(self.red.position)
        glBegin(GL_LINES)
        glColor4f(COL_RED[0], COL_RED[1], COL_RED[2], 0.3)
        glVertex3f(gx, gy, gz)
        glVertex3f(gx, 0, gz)
        glEnd()

        glDisable(GL_LINE_STIPPLE)

    # ──────────────────────────────────────────
    #  2D HUD Overlay
    # ──────────────────────────────────────────

    def _draw_hud(self, screen: pygame.Surface):
        """Draw 2D HUD text overlay using Pygame blitting."""
        font = pygame.font.SysFont('Consolas', 14)
        font_big = pygame.font.SysFont('Consolas', 16, bold=True)
        font_small = pygame.font.SysFont('Consolas', 11)

        rng = compute_range(self.blue.position, self.red.position)
        state_name = self.fsm.state.name

        # Semi-transparent background panel
        panel_w, panel_h = 320, 380
        panel = pygame.Surface((panel_w, panel_h), pygame.SRCALPHA)
        panel.fill((15, 20, 35, 200))
        pygame.draw.rect(panel, (60, 70, 100), (0, 0, panel_w, panel_h), 1)
        screen.blit(panel, (10, 10))

        x, y = 20, 16
        lh = 18

        # Title
        title_surf = font_big.render("DRONE DOGFIGHT — 3D", True, (60, 230, 230))
        screen.blit(title_surf, (x, y)); y += lh + 4
        pygame.draw.line(screen, (60, 70, 100), (x, y), (x + panel_w - 20, y), 1)
        y += 6

        state_colors = {
            'IDLE': (180, 185, 195), 'TAKEOFF': (60, 230, 230),
            'SEARCH': (255, 190, 50), 'TRACK': (60, 140, 255),
            'ENGAGE': (255, 70, 70), 'RTL': (50, 220, 120),
            'COMPLETE': (50, 220, 120),
        }
        rng_color = (255, 70, 70) if rng < 5 else ((255, 190, 50) if rng < 20 else (230, 235, 245))

        algo_disp = 'VEDIC-X (T-AES)' if self.algorithm == 'vedic_x' else 'VEDIC (SPACE)'
        lines = [
            (f"Time:       {self.time:.1f}s", (230, 235, 245)),
            (f"Sim Speed:  {self.sim_speed:.1f}x", (180, 185, 195)),
            (f"State:      {state_name}", state_colors.get(state_name, (230, 235, 245))),
            (f"Guidance:   {algo_disp}",
             (50, 220, 120) if self.algorithm == 'vedic_x' else (60, 230, 230)),
            (f"Range:      {rng:.1f} m", rng_color),
            (f"Min Range:  {self.min_range:.1f} m", (255, 190, 50)),
            ("", (0, 0, 0)),
            (f"── BLUE (6DOF) ──", (60, 140, 255)),
            (f"Speed:    {self.blue.speed:.1f} m/s", (60, 140, 255)),
            (f"Altitude: {self.blue.altitude:.1f} m", (60, 140, 255)),
            (f"Roll:     {np.degrees(self.blue.roll):.1f}°", (60, 140, 255)),
            (f"Pitch:    {np.degrees(self.blue.pitch):.1f}°", (60, 140, 255)),
            (f"Yaw:      {np.degrees(self.blue.yaw):.1f}°", (60, 140, 255)),
            (f"Thrust:   {self.blue.total_thrust:.1f} N", (60, 140, 255)),
            (f"Motors:   {' '.join(f'{t:.0f}' for t in self.blue.motor_thrusts)}",
             (60, 140, 255)),
            ("", (0, 0, 0)),
            (f"── RED ──", (255, 70, 70)),
            (f"Speed:    {np.linalg.norm(self.red.velocity):.1f} m/s", (255, 70, 70)),
        ]

        if self.intercept_achieved:
            lines.append((f"★ INTERCEPT @ {self.intercept_time:.1f}s", (50, 220, 120)))

        for text, color in lines:
            if text:
                rendered = font.render(text, True, color)
                screen.blit(rendered, (x, y))
            y += lh

        # Controls hint
        hint_y = self.screen_h - 28
        hint = font_small.render(
            "[SPACE] Pause  [V/F] VEDIC/VEDIC-X  [C] Camera  [R] Reset  "
            "[+/-] Speed  [G] Grid  [T] Trails  [ESC] Quit",
            True, (180, 185, 195)
        )
        screen.blit(hint, (10, hint_y))

        # Paused overlay
        if self.paused:
            pause_font = pygame.font.SysFont('Consolas', 36, bold=True)
            pause_txt = pause_font.render("PAUSED", True, (255, 190, 50))
            screen.blit(pause_txt,
                        (self.screen_w // 2 - 70, self.screen_h // 2 - 20))

    # ──────────────────────────────────────────
    #  Main Loop
    # ──────────────────────────────────────────

    def toggle_algorithm(self):
        """Hot-swap live between VEDIC (SPACE 2026) and VEDIC-X (T-AES)."""
        self.algorithm = 'vedic' if self.algorithm == 'vedic_x' else 'vedic_x'
        self.vedic = self._controllers[self.algorithm]
        self.vedic_cfg = self.vedic.cfg
        self.use_fuzzy = (self.algorithm == 'vedic_x')

    def reset(self):
        """Reset simulation."""
        self.__init__({
            'algorithm': self.algorithm,
            'target_pattern': self.target_pattern,
            'red_speed': self.red_speed_cfg,
            'blue_config': self.blue_cfg,
            'screen_width': self.screen_w,
            'screen_height': self.screen_h,
        })
        self.fsm.force_start()

    def run(self):
        """Main game loop with OpenGL rendering."""
        pygame.init()
        pygame.display.set_caption(
            "Autonomous Drone Dogfight — 3D Visual Simulation"
        )
        screen = pygame.display.set_mode(
            (self.screen_w, self.screen_h),
            DOUBLEBUF | OPENGL
        )
        clock = pygame.time.Clock()

        # OpenGL setup
        glEnable(GL_DEPTH_TEST)
        glEnable(GL_BLEND)
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA)
        glClearColor(*COL_GROUND)
        glLineWidth(1.0)

        # Enable fog for depth perception
        glEnable(GL_FOG)
        glFogi(GL_FOG_MODE, GL_EXP2)
        glFogfv(GL_FOG_COLOR, [COL_GROUND[0], COL_GROUND[1],
                                COL_GROUND[2], 1.0])
        glFogf(GL_FOG_DENSITY, 0.003)
        glFogf(GL_FOG_START, 50.0)
        glFogf(GL_FOG_END, 500.0)
        glHint(GL_FOG_HINT, GL_NICEST)

        # Perspective projection
        glMatrixMode(GL_PROJECTION)
        glLoadIdentity()
        gluPerspective(60, self.screen_w / self.screen_h, 0.5, 2000.0)
        glMatrixMode(GL_MODELVIEW)

        self.fsm.force_start()

        # Create a 2D overlay surface for HUD
        hud_surface = pygame.Surface((self.screen_w, self.screen_h),
                                     pygame.SRCALPHA)

        running = True
        while running:
            # ── Event handling ──
            for event in pygame.event.get():
                if event.type == QUIT:
                    running = False
                elif event.type == KEYDOWN:
                    if event.key == K_ESCAPE:
                        running = False
                    elif event.key == K_SPACE:
                        self.paused = not self.paused
                    elif event.key in (K_f, K_v):
                        self.toggle_algorithm()
                    elif event.key in (K_PLUS, K_EQUALS, K_KP_PLUS):
                        self.sim_speed = min(10.0, self.sim_speed * 1.5)
                    elif event.key in (K_MINUS, K_KP_MINUS):
                        self.sim_speed = max(0.1, self.sim_speed / 1.5)
                    elif event.key == K_r:
                        self.reset()
                    elif event.key == K_g:
                        self.show_grid = not self.show_grid
                    elif event.key == K_t:
                        self.show_trails = not self.show_trails
                    elif event.key == K_c:
                        self.camera.chase_mode = not self.camera.chase_mode
                elif event.type == MOUSEBUTTONDOWN:
                    if event.button == 1:  # Left click
                        self._mouse_dragging = True
                        self._prev_mouse = event.pos
                elif event.type == MOUSEBUTTONUP:
                    if event.button == 1:
                        self._mouse_dragging = False
                elif event.type == MOUSEMOTION:
                    if self._mouse_dragging:
                        dx = event.pos[0] - self._prev_mouse[0]
                        dy = event.pos[1] - self._prev_mouse[1]
                        self.camera.orbit(dx, dy)
                        self._prev_mouse = event.pos
                elif event.type == MOUSEWHEEL:
                    self.camera.zoom(event.y)

            # ── Simulation steps ──
            if (not self.paused and self.time < self.max_time and
                    self.fsm.state != DroneState.COMPLETE):
                steps_per_frame = max(1, int(self.sim_speed))
                for _ in range(steps_per_frame):
                    self._step()
                    if (self.fsm.state == DroneState.COMPLETE or
                            self.time >= self.max_time):
                        break

            # ── Update camera target (midpoint) ──
            mid = (self.blue.position + self.red.position) / 2
            self.camera.target += (mid - self.camera.target) * 0.05

            # Auto-zoom
            rng = compute_range(self.blue.position, self.red.position)
            desired_dist = max(20.0, min(200.0, rng * 2.5))
            self.camera.distance += (desired_dist - self.camera.distance) * 0.03

            # Chase cam
            if self.camera.chase_mode:
                behind = self.blue.position - np.array([
                    15 * np.cos(self.blue.yaw),
                    15 * np.sin(self.blue.yaw),
                    5.0
                ])
                chase_target = self.blue.position.copy()
                self.camera.target += (chase_target - self.camera.target) * 0.1
                # Point camera from behind
                diff = self.blue.position - behind
                self.camera.azimuth = math.degrees(
                    math.atan2(diff[1], diff[0]))
                self.camera.elevation = 25.0
                self.camera.distance = 25.0

            # ── 3D Render ──
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)

            # Draw sky gradient background (before camera)
            glMatrixMode(GL_PROJECTION)
            glPushMatrix()
            glLoadIdentity()
            glOrtho(0, 1, 0, 1, -1, 1)
            glMatrixMode(GL_MODELVIEW)
            glPushMatrix()
            glLoadIdentity()
            glDisable(GL_DEPTH_TEST)
            glDisable(GL_FOG)

            glBegin(GL_QUADS)
            glColor4f(*COL_SKY_BOT)  # Bottom horizon
            glVertex2f(0, 0)
            glVertex2f(1, 0)
            glColor4f(*COL_SKY_TOP)  # Top of sky
            glVertex2f(1, 1)
            glVertex2f(0, 1)
            glEnd()

            glEnable(GL_DEPTH_TEST)
            glEnable(GL_FOG)
            glMatrixMode(GL_PROJECTION)
            glPopMatrix()
            glMatrixMode(GL_MODELVIEW)
            glPopMatrix()

            # Clear only depth (keep sky gradient)
            glClear(GL_DEPTH_BUFFER_BIT)
            self.camera.apply()

            if self.show_grid:
                self._draw_ground_grid()
            self._draw_geofence()
            self._draw_home_marker()
            self._draw_altitude_lines()

            if self.show_trails:
                self._draw_trails()

            self._draw_los_line()
            self._draw_kill_sphere()
            self._draw_intercept_flash()

            # Draw drones
            self._draw_quadrotor(
                self.blue.position,
                self.blue.roll, self.blue.pitch, self.blue.yaw,
                COL_BLUE, arm_len=3.0,
                motor_thrusts=self.blue.motor_thrusts
            )
            red_yaw = self.red.yaw if hasattr(self.red, 'yaw') else 0.0
            self._draw_quadrotor(
                self.red.position, 0.0, 0.0, red_yaw,
                COL_RED, arm_len=2.5
            )

            # ── 2D HUD Overlay using glDrawPixels ──
            glMatrixMode(GL_PROJECTION)
            glPushMatrix()
            glLoadIdentity()
            glOrtho(0, self.screen_w, 0, self.screen_h, -1, 1)
            glMatrixMode(GL_MODELVIEW)
            glPushMatrix()
            glLoadIdentity()
            glDisable(GL_DEPTH_TEST)
            glDisable(GL_FOG)

            # Render HUD to pygame surface
            hud_surface.fill((0, 0, 0, 0))
            self._draw_hud(hud_surface)

            # Blit via glDrawPixels (reliable, no texture needed)
            hud_data = pygame.image.tostring(hud_surface, "RGBA", True)
            glEnable(GL_BLEND)
            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA)
            glRasterPos2i(0, 0)
            glDrawPixels(self.screen_w, self.screen_h,
                         GL_RGBA, GL_UNSIGNED_BYTE, hud_data)

            # Restore 3D projection
            glEnable(GL_DEPTH_TEST)
            glEnable(GL_FOG)
            glMatrixMode(GL_PROJECTION)
            glPopMatrix()
            glMatrixMode(GL_MODELVIEW)
            glPopMatrix()

            pygame.display.flip()
            clock.tick(self.fps)

        # Finalise
        self.logger.finalise({
            'intercept': self.intercept_achieved,
            'intercept_time': self.intercept_time,
            'min_range': self.min_range,
            'duration': self.time,
            'transitions': self.fsm.transition_log,
        })
        pygame.quit()
