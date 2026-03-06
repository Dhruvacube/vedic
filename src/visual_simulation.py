"""
Real-time visual drone dogfight simulation using Pygame.

Renders a top-down 2D view of the Blue (defender) vs Red (target) engagement.
Integrates the existing simulation subsystems (FSM, Camera, Kalman, Guidance)
and adds a Fuzzy Logic guidance option that can be toggled live.

Controls:
  SPACE  - Pause / Resume
  F      - Toggle Fuzzy Logic / PN guidance
  +/-    - Speed up / slow down simulation
  R      - Restart simulation
  G      - Toggle grid
  T      - Toggle trails
  ESC    - Quit
"""

import sys
import os
import math
import numpy as np
import pygame

# Ensure project root is on the path
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from src.drone_dynamics import DroneDynamics, TargetDrone
from src.fsm import DogfightFSM, DroneState
from src.camera_model import CameraModel
from src.kalman_filter import KalmanFilter3D
from src.guidance import ProportionalNavigation, PurePursuitGuidance, AugmentedProportionalNavigation
from src.visual_servoing import VisualServoController
from src.fuzzy_logic import FuzzyDefenderController
from src.flight_logger import FlightLogger
from src import defaults as D
from src.utils import (compute_range, body_to_inertial, inertial_to_body,
                       wrap_angle, compute_closing_velocity, compute_los_angle)


# ═══════════════════════════════════════════════════
#  COLOR PALETTE
# ═══════════════════════════════════════════════════
BLACK       = (10,  10,  15)
DARK_BG     = (18,  18,  28)
GRID_COLOR  = (35,  40,  55)
GRID_MAJOR  = (50,  55,  75)
WHITE       = (230, 235, 245)
SOFT_WHITE  = (180, 185, 195)

BLUE_BRIGHT = (60,  140, 255)
BLUE_DIM    = (30,  70,  130)
BLUE_TRAIL  = (40,  100, 220, 120)

RED_BRIGHT  = (255, 70,  70)
RED_DIM     = (140, 35,  35)
RED_TRAIL   = (220, 50,  50, 120)

GREEN       = (50,  220, 120)
AMBER       = (255, 190, 50)
CYAN        = (60,  230, 230)
MAGENTA     = (200, 80,  220)
ORANGE      = (255, 140, 40)

GEOFENCE_COLOR = (255, 200, 60, 80)
KILL_RING      = (255, 80,  80, 100)

HUD_BG      = (15,  20,  35, 200)
HUD_BORDER  = (60,  70,  100)


# ═══════════════════════════════════════════════════
#  VISUAL SIMULATION
# ═══════════════════════════════════════════════════

class VisualDogfightSimulation:
    """
    Pygame-based real-time visual drone dogfight simulation.

    Wraps the existing subsystems and adds real-time rendering.
    """

    def __init__(self, config: dict = None):
        cfg = config or {}

        # Display
        self.screen_w = cfg.get('screen_width', 1280)
        self.screen_h = cfg.get('screen_height', 800)
        self.fps = cfg.get('fps', 60)

        # Simulation
        self.dt = cfg.get('dt', 0.05)
        self.max_time = cfg.get('max_time', 120.0)
        self.time = 0.0
        self.sim_speed = 1.0          # multiplier
        self.paused = False
        self.use_fuzzy = cfg.get('use_fuzzy', True)
        self.show_grid = True
        self.show_trails = True

        # World → Screen mapping
        self.pixels_per_meter = cfg.get('zoom', 4.0)
        self.camera_x = 0.0   # world coords that map to screen center
        self.camera_y = 0.0

        # ── Blue Team (Defender) ──
        blue_start = np.array(cfg.get('blue_start', [0.0, 0.0, -2.0]))
        self.blue = DroneDynamics(
            initial_pos=blue_start,
            initial_yaw=0.0,
            max_speed=cfg.get('blue_max_speed', D.BLUE_MAX_SPEED),
            max_climb_rate=D.BLUE_MAX_CLIMB,
            response_time=D.BLUE_RESPONSE_TIME
        )

        # ── Red Team (Target) ──
        red_start = np.array(cfg.get('red_start', [80.0, 30.0, -20.0]))
        self.red = TargetDrone(
            initial_pos=red_start,
            pattern=cfg.get('target_pattern', 'figure8'),
            speed=cfg.get('red_speed', 6.0),
            pattern_radius=cfg.get('pattern_radius', 40.0),
            altitude=cfg.get('target_altitude', 20.0)
        )

        # ── Subsystems ──
        self.fsm = DogfightFSM(cfg.get('fsm_config', {}))
        self.camera = CameraModel(
            target_physical_width=cfg.get('target_width', 1.0)
        )
        self.kalman = KalmanFilter3D(dt=self.dt)
        self.pn = AugmentedProportionalNavigation(
            nav_constant=cfg.get('nav_constant', D.NAV_CONSTANT),
            pursuit_speed=cfg.get('pursuit_speed', D.PURSUIT_SPEED)
        )
        self.pp = PurePursuitGuidance(
            pursuit_speed=cfg.get('pursuit_speed', D.PURSUIT_SPEED)
        )
        self.ibvs = VisualServoController()
        self.fuzzy = FuzzyDefenderController(
            max_speed=cfg.get('blue_max_speed', D.FUZZY_MAX_SPEED)
        )

        # Geofence
        self.geofence_radius = cfg.get('geofence_radius', 200.0)

        # Trails (store world positions)
        self.blue_trail: list[tuple[float, float]] = []
        self.red_trail:  list[tuple[float, float]] = []
        self.trail_max = 2000

        # State tracking
        self.intercept_achieved = False
        self.intercept_time = None
        self.min_range = float('inf')
        self.result_text = ""
        self._intercept_cooldown = 0.0

        # Flight logger
        self.logger = FlightLogger(
            mission_id=cfg.get('mission_id', None),
            output_dir=cfg.get('log_dir', None)
        )

    # ──────────────────────────────────────────
    #  Coordinate helpers
    # ──────────────────────────────────────────

    def world_to_screen(self, wx: float, wy: float) -> tuple[int, int]:
        """Convert NED world X,Y to screen pixels.  North=up, East=right."""
        sx = int((wy - self.camera_y) * self.pixels_per_meter + self.screen_w / 2)
        sy = int(-(wx - self.camera_x) * self.pixels_per_meter + self.screen_h / 2)
        return sx, sy

    # ──────────────────────────────────────────
    #  Simulation step (mirrors simulation.py)
    # ──────────────────────────────────────────

    def _step(self):
        """One OODA-loop iteration — reuses existing subsystems."""

        # ── OBSERVE ──
        rel_body = self.blue.get_body_frame_relative(self.red.position)
        detection = self.camera.project_to_image(rel_body)

        # ── ORIENT (Kalman) ──
        if detection['visible']:
            est_range = detection['range_est']
            los_dir = rel_body / np.linalg.norm(rel_body)
            est_body = los_dir * est_range
            est_inertial = self.blue.position + body_to_inertial(est_body, self.blue.yaw)
            if not self.kalman.initialized:
                self.kalman.initialize(est_inertial)
            else:
                self.kalman.predict(self.dt)
                self.kalman.update(est_inertial)
        else:
            if self.kalman.initialized:
                self.kalman.predict(self.dt)

        # ── DECIDE (FSM) ──
        true_range = compute_range(self.blue.position, self.red.position)
        sensor_data = {
            'altitude': self.blue.altitude,
            'position': self.blue.position,
            'target_visible': detection['visible'],
            'target_range': detection.get('range_est', float('inf')) if detection['visible'] else float('inf'),
            'target_confidence': 0.85 if detection['visible'] else 0.0,
            'battery_percent': 80.0,
            'distance_from_home': self.blue.distance_from_home,
            'arm_command': True,
        }
        action = self.fsm.update(self.dt, sensor_data)

        # ── ACT ──
        cmd_vx, cmd_vy, cmd_vz, cmd_yaw = 0.0, 0.0, 0.0, 0.0

        if action['mode'] == 'takeoff':
            cmd_vz = action['vz']

        elif action['mode'] == 'search':
            cmd_yaw = action['yaw_rate']

        elif action['mode'] in ('track', 'engage'):
            if self.kalman.initialized and not self.kalman.is_track_lost:
                target_pos = self.kalman.position
                target_vel = self.kalman.velocity

                # ── PN computes the intercept velocity vector (lead-angle) ──
                vel_cmd = self.pn.compute(
                    self.blue.position, self.blue.velocity,
                    target_pos, target_vel, self.dt
                )

                if self.use_fuzzy:
                    # ── FUZZY modulates the speed magnitude ──
                    rng = compute_range(self.blue.position, target_pos)
                    closing = compute_closing_velocity(
                        self.blue.position, self.blue.velocity,
                        target_pos, target_vel
                    )
                    los = compute_los_angle(self.blue.position, target_pos)
                    bearing_err = wrap_angle(los - self.blue.yaw)
                    fz = self.fuzzy.compute(rng, closing, bearing_err)

                    # Scale PN direction by fuzzy speed
                    pn_speed = np.linalg.norm(vel_cmd)
                    if pn_speed > 1e-6:
                        vel_cmd = (vel_cmd / pn_speed) * fz['speed']

                vel_body = inertial_to_body(vel_cmd, self.blue.yaw)
                cmd_vx, cmd_vy, cmd_vz = vel_body

                # Yaw control: IBVS if target visible, else point at Kalman estimate
                if detection['visible']:
                    ibvs_cmd = self.ibvs.compute(detection, self.dt)
                    cmd_yaw = ibvs_cmd['yaw_rate']
                else:
                    target_dir = target_pos - self.blue.position
                    desired = np.arctan2(target_dir[1], target_dir[0])
                    cmd_yaw = np.clip(wrap_angle(desired - self.blue.yaw) * 2.0,
                                      -np.radians(60), np.radians(60))
            else:
                # Track lost — fly toward last known position while scanning
                if self.kalman.initialized:
                    last_pos = self.kalman.position
                    direction = last_pos - self.blue.position
                    dist = np.linalg.norm(direction)
                    if dist > 1.0:
                        vel_cmd = (direction / dist) * D.PURSUIT_SPEED
                        vel_body = inertial_to_body(vel_cmd, self.blue.yaw)
                        cmd_vx, cmd_vy, cmd_vz = vel_body
                        desired = np.arctan2(direction[1], direction[0])
                        cmd_yaw = np.clip(wrap_angle(desired - self.blue.yaw) * 2.0,
                                          -np.radians(60), np.radians(60))
                    else:
                        cmd_yaw = self.fsm.search_yaw_rate
                        cmd_vx = D.PURSUIT_SPEED * 0.5
                else:
                    cmd_yaw = self.fsm.search_yaw_rate
                    cmd_vx = D.PURSUIT_SPEED * 0.5

        elif action['mode'] == 'rtl':
            direction = self.blue.home_position - self.blue.position
            dist = np.linalg.norm(direction)
            if dist > 1.0:
                vel_cmd = (direction / dist) * 5.0
                vel_body = inertial_to_body(vel_cmd, self.blue.yaw)
                cmd_vx, cmd_vy, cmd_vz = vel_body

        self.blue.update(self.dt, cmd_vx, cmd_vy, cmd_vz, cmd_yaw)
        self.red.update(self.dt)

        # ── Record trails ──
        self.blue_trail.append((self.blue.position[0], self.blue.position[1]))
        self.red_trail.append((self.red.position[0], self.red.position[1]))
        if len(self.blue_trail) > self.trail_max:
            self.blue_trail.pop(0)
        if len(self.red_trail) > self.trail_max:
            self.red_trail.pop(0)

        # ── Intercept check (allow multiple with cooldown) ──
        rng = compute_range(self.blue.position, self.red.position)
        if rng < self.min_range:
            self.min_range = rng

        intercept_cooldown = getattr(self, '_intercept_cooldown', 0.0)
        if rng < self.fsm.kill_radius and intercept_cooldown <= 0.0:
            if not self.intercept_achieved:
                self.intercept_achieved = True
                self.intercept_time = self.time
            self._intercept_cooldown = 10.0  # 10s cooldown between logged intercepts
            self.logger.log_intercept(
                self.time, rng, self.blue.position, self.red.position
            )
        # Decrement cooldown
        if intercept_cooldown > 0.0:
            self._intercept_cooldown = intercept_cooldown - self.dt

        # ── Flight Logger tick ──
        guidance_mode = 'fuzzy' if self.use_fuzzy else action['mode']
        closing = compute_closing_velocity(
            self.blue.position, self.blue.velocity,
            self.red.position, self.red.velocity
        )
        kalman_pos = self.kalman.position if self.kalman.initialized else None
        self.logger.log_tick(
            sim_time=self.time,
            blue_pos=self.blue.position, blue_vel=self.blue.velocity,
            blue_yaw=self.blue.yaw, blue_speed=self.blue.speed,
            blue_altitude=self.blue.altitude,
            red_pos=self.red.position, red_vel=self.red.velocity,
            rng=rng, fsm_state=self.fsm.state.name,
            guidance_mode=guidance_mode,
            cmd_vx=cmd_vx, cmd_vy=cmd_vy, cmd_vz=cmd_vz,
            cmd_yaw_rate=cmd_yaw,
            target_visible=detection['visible'],
            target_range_est=detection.get('range_est', 0.0),
            kalman_pos=kalman_pos, closing_velocity=closing,
        )

        self.time += self.dt

    # ──────────────────────────────────────────
    #  Drawing
    # ──────────────────────────────────────────

    def _draw_grid(self, surface: pygame.Surface):
        """Draw ground reference grid."""
        spacing = 20  # metres
        # How many grid lines fit on screen
        half_w = (self.screen_w / 2) / self.pixels_per_meter
        half_h = (self.screen_h / 2) / self.pixels_per_meter

        min_x = self.camera_x - half_h - spacing
        max_x = self.camera_x + half_h + spacing
        min_y = self.camera_y - half_w - spacing
        max_y = self.camera_y + half_w + spacing

        start_x = int(min_x // spacing) * spacing
        start_y = int(min_y // spacing) * spacing

        for gx in np.arange(start_x, max_x, spacing):
            s1 = self.world_to_screen(gx, min_y)
            s2 = self.world_to_screen(gx, max_y)
            color = GRID_MAJOR if int(gx) % 100 == 0 else GRID_COLOR
            pygame.draw.line(surface, color, s1, s2, 1)

        for gy in np.arange(start_y, max_y, spacing):
            s1 = self.world_to_screen(min_x, gy)
            s2 = self.world_to_screen(max_x, gy)
            color = GRID_MAJOR if int(gy) % 100 == 0 else GRID_COLOR
            pygame.draw.line(surface, color, s1, s2, 1)

    def _draw_geofence(self, surface: pygame.Surface):
        """Draw geofence boundary circle."""
        cx, cy = self.world_to_screen(0, 0)
        radius = int(self.geofence_radius * self.pixels_per_meter)
        # Dashed circle approximation
        segments = 60
        pts = []
        for i in range(segments + 1):
            angle = 2 * math.pi * i / segments
            wx = self.geofence_radius * math.cos(angle)
            wy = self.geofence_radius * math.sin(angle)
            pts.append(self.world_to_screen(wx, wy))
        for i in range(0, len(pts) - 1, 2):
            pygame.draw.line(surface, AMBER, pts[i], pts[min(i+1, len(pts)-1)], 1)

    def _draw_trails(self, surface: pygame.Surface):
        """Draw flight path breadcrumbs."""
        # Blue trail
        if len(self.blue_trail) > 1:
            for i in range(1, len(self.blue_trail)):
                alpha = i / len(self.blue_trail)
                color = (
                    int(BLUE_DIM[0] + (BLUE_BRIGHT[0] - BLUE_DIM[0]) * alpha),
                    int(BLUE_DIM[1] + (BLUE_BRIGHT[1] - BLUE_DIM[1]) * alpha),
                    int(BLUE_DIM[2] + (BLUE_BRIGHT[2] - BLUE_DIM[2]) * alpha),
                )
                p1 = self.world_to_screen(*self.blue_trail[i - 1])
                p2 = self.world_to_screen(*self.blue_trail[i])
                pygame.draw.line(surface, color, p1, p2, 2)

        # Red trail
        if len(self.red_trail) > 1:
            for i in range(1, len(self.red_trail)):
                alpha = i / len(self.red_trail)
                color = (
                    int(RED_DIM[0] + (RED_BRIGHT[0] - RED_DIM[0]) * alpha),
                    int(RED_DIM[1] + (RED_BRIGHT[1] - RED_DIM[1]) * alpha),
                    int(RED_DIM[2] + (RED_BRIGHT[2] - RED_DIM[2]) * alpha),
                )
                p1 = self.world_to_screen(*self.red_trail[i - 1])
                p2 = self.world_to_screen(*self.red_trail[i])
                pygame.draw.line(surface, color, p1, p2, 2)

    def _draw_drone(self, surface: pygame.Surface, pos: np.ndarray,
                    yaw: float, color: tuple, size: int = 14,
                    label: str = ""):
        """Draw a single drone as a triangle pointing along its heading."""
        sx, sy = self.world_to_screen(pos[0], pos[1])

        # Triangle vertices in screen space (rotated by yaw)
        # In screen space: up=-Y is North, right=+X is East
        # yaw=0 is North
        angle = -yaw + math.pi / 2  # convert NED yaw to screen angle
        pts = []
        for offset_angle, dist in [(0, size), (2.4, size * 0.65), (-2.4, size * 0.65)]:
            a = angle + offset_angle
            px = sx + int(dist * math.cos(a))
            py = sy - int(dist * math.sin(a))
            pts.append((px, py))

        pygame.draw.polygon(surface, color, pts)
        pygame.draw.polygon(surface, WHITE, pts, 1)

        # Heading line
        hx = sx + int(size * 1.4 * math.cos(angle))
        hy = sy - int(size * 1.4 * math.sin(angle))
        pygame.draw.line(surface, color, (sx, sy), (hx, hy), 2)

        # Label
        if label:
            font = pygame.font.SysFont('Consolas', 12)
            lbl = font.render(label, True, color)
            surface.blit(lbl, (sx + size + 4, sy - 8))

    def _draw_kill_ring(self, surface: pygame.Surface):
        """Draw kill-radius ring around blue drone."""
        sx, sy = self.world_to_screen(self.blue.position[0], self.blue.position[1])
        r = int(self.fsm.kill_radius * self.pixels_per_meter)
        if r > 2:
            # Draw with alpha via a temp surface
            ring_surf = pygame.Surface((r * 2 + 2, r * 2 + 2), pygame.SRCALPHA)
            pygame.draw.circle(ring_surf, (*RED_BRIGHT, 40), (r + 1, r + 1), r, 1)
            surface.blit(ring_surf, (sx - r - 1, sy - r - 1))

    def _draw_los_line(self, surface: pygame.Surface):
        """Draw line-of-sight from blue to red."""
        p1 = self.world_to_screen(self.blue.position[0], self.blue.position[1])
        p2 = self.world_to_screen(self.red.position[0], self.red.position[1])

        rng = compute_range(self.blue.position, self.red.position)
        if rng < self.fsm.kill_radius:
            color = RED_BRIGHT
        elif rng < 30:
            color = AMBER
        else:
            color = (*SOFT_WHITE[:3],)

        # Dashed line
        dx = p2[0] - p1[0]
        dy = p2[1] - p1[1]
        dist = math.hypot(dx, dy)
        if dist < 1:
            return
        dash_len = 8
        n_dashes = max(1, int(dist / (dash_len * 2)))
        for i in range(n_dashes):
            t1 = (2 * i * dash_len) / dist
            t2 = ((2 * i + 1) * dash_len) / dist
            if t1 > 1:
                break
            t2 = min(t2, 1.0)
            s = (int(p1[0] + dx * t1), int(p1[1] + dy * t1))
            e = (int(p1[0] + dx * t2), int(p1[1] + dy * t2))
            pygame.draw.line(surface, color, s, e, 1)

    def _draw_fov_cone(self, surface: pygame.Surface):
        """Draw camera field-of-view cone from blue drone."""
        sx, sy = self.world_to_screen(self.blue.position[0], self.blue.position[1])
        fov_half = math.radians(35)  # rough camera FOV
        cone_len = 60  # pixels

        angle = -self.blue.yaw + math.pi / 2

        left_a = angle + fov_half
        right_a = angle - fov_half

        lx = sx + int(cone_len * math.cos(left_a))
        ly = sy - int(cone_len * math.sin(left_a))
        rx = sx + int(cone_len * math.cos(right_a))
        ry = sy - int(cone_len * math.sin(right_a))

        cone_surf = pygame.Surface((self.screen_w, self.screen_h), pygame.SRCALPHA)
        pygame.draw.polygon(cone_surf, (CYAN[0], CYAN[1], CYAN[2], 25),
                            [(sx, sy), (lx, ly), (rx, ry)])
        pygame.draw.line(cone_surf, (*CYAN, 60), (sx, sy), (lx, ly), 1)
        pygame.draw.line(cone_surf, (*CYAN, 60), (sx, sy), (rx, ry), 1)
        surface.blit(cone_surf, (0, 0))

    def _draw_home_marker(self, surface: pygame.Surface):
        """Draw home/launch position marker."""
        hx, hy = self.world_to_screen(0, 0)
        pygame.draw.circle(surface, GREEN, (hx, hy), 6, 2)
        pygame.draw.line(surface, GREEN, (hx - 4, hy), (hx + 4, hy), 1)
        pygame.draw.line(surface, GREEN, (hx, hy - 4), (hx, hy + 4), 1)

    def _draw_intercept_flash(self, surface: pygame.Surface):
        """Draw intercept burst effect."""
        if self.intercept_achieved and self.intercept_time is not None:
            elapsed = self.time - self.intercept_time
            if elapsed < 2.0:
                alpha = max(0, int(200 * (1 - elapsed / 2.0)))
                sx, sy = self.world_to_screen(self.red.position[0], self.red.position[1])
                radius = int(20 + elapsed * 30)
                flash = pygame.Surface((radius * 2, radius * 2), pygame.SRCALPHA)
                pygame.draw.circle(flash, (255, 255, 100, alpha), (radius, radius), radius)
                surface.blit(flash, (sx - radius, sy - radius))

    def _draw_hud(self, surface: pygame.Surface):
        """Draw heads-up display overlay."""
        font = pygame.font.SysFont('Consolas', 14)
        font_big = pygame.font.SysFont('Consolas', 16, bold=True)

        rng = compute_range(self.blue.position, self.red.position)
        state_name = self.fsm.state.name

        # Background panel
        panel_w, panel_h = 300, 280
        panel = pygame.Surface((panel_w, panel_h), pygame.SRCALPHA)
        panel.fill(HUD_BG)
        pygame.draw.rect(panel, HUD_BORDER, (0, 0, panel_w, panel_h), 1)
        surface.blit(panel, (10, 10))

        x, y = 20, 16
        line_h = 20

        # Title
        title = font_big.render("DRONE DOGFIGHT", True, CYAN)
        surface.blit(title, (x, y)); y += line_h + 4

        # Separator
        pygame.draw.line(surface, HUD_BORDER, (x, y), (x + panel_w - 20, y), 1)
        y += 6

        lines = [
            (f"Time:      {self.time:.1f}s", WHITE),
            (f"Sim Speed: {self.sim_speed:.1f}x", SOFT_WHITE),
            (f"State:     {state_name}", self._state_color(state_name)),
            (f"Guidance:  {'FUZZY' if self.use_fuzzy else 'PN'}", MAGENTA if self.use_fuzzy else CYAN),
            (f"Range:     {rng:.1f} m", self._range_color(rng)),
            (f"Blue Spd:  {self.blue.speed:.1f} m/s", BLUE_BRIGHT),
            (f"Blue Alt:  {self.blue.altitude:.1f} m", BLUE_BRIGHT),
            (f"Red Spd:   {np.linalg.norm(self.red.velocity):.1f} m/s", RED_BRIGHT),
            (f"Min Range: {self.min_range:.1f} m", AMBER),
        ]

        if self.intercept_achieved:
            lines.append((f"INTERCEPT @ {self.intercept_time:.1f}s", GREEN))

        for text, color in lines:
            rendered = font.render(text, True, color)
            surface.blit(rendered, (x, y))
            y += line_h

        # Controls hint at bottom
        hint_y = self.screen_h - 28
        hint = font.render("[SPACE] Pause  [F] Toggle Fuzzy/PN  [R] Reset  [+/-] Speed  [ESC] Quit", True, SOFT_WHITE)
        surface.blit(hint, (10, hint_y))

        # Paused overlay
        if self.paused:
            pause_font = pygame.font.SysFont('Consolas', 36, bold=True)
            pause_txt = pause_font.render("PAUSED", True, AMBER)
            surface.blit(pause_txt, (self.screen_w // 2 - 70, self.screen_h // 2 - 20))

    def _draw_compass(self, surface: pygame.Surface):
        """Draw a small compass rose."""
        cx, cy = self.screen_w - 50, 60
        r = 30
        font = pygame.font.SysFont('Consolas', 12, bold=True)

        pygame.draw.circle(surface, HUD_BORDER, (cx, cy), r, 1)
        for label, angle in [('N', 90), ('E', 0), ('S', -90), ('W', 180)]:
            lx = cx + int((r + 12) * math.cos(math.radians(angle)))
            ly = cy - int((r + 12) * math.sin(math.radians(angle)))
            txt = font.render(label, True, AMBER if label == 'N' else SOFT_WHITE)
            surface.blit(txt, (lx - 4, ly - 7))
            ix = cx + int(r * 0.7 * math.cos(math.radians(angle)))
            iy = cy - int(r * 0.7 * math.sin(math.radians(angle)))
            pygame.draw.line(surface, SOFT_WHITE, (cx, cy), (ix, iy), 1)

    @staticmethod
    def _state_color(state: str) -> tuple:
        return {
            'IDLE': SOFT_WHITE, 'TAKEOFF': CYAN, 'SEARCH': AMBER,
            'TRACK': BLUE_BRIGHT, 'ENGAGE': RED_BRIGHT,
            'RTL': GREEN, 'COMPLETE': GREEN,
        }.get(state, WHITE)

    @staticmethod
    def _range_color(rng: float) -> tuple:
        if rng < 5:
            return RED_BRIGHT
        elif rng < 20:
            return AMBER
        else:
            return WHITE

    # ──────────────────────────────────────────
    #  Main loop
    # ──────────────────────────────────────────

    def reset(self):
        """Reset simulation to initial state."""
        self.__init__({
            'use_fuzzy': self.use_fuzzy,
            'screen_width': self.screen_w,
            'screen_height': self.screen_h,
        })
        self.fsm.force_start()

    def run(self):
        """Main game loop."""
        pygame.init()
        pygame.display.set_caption("Autonomous Drone Dogfight — Visual Simulation")
        screen = pygame.display.set_mode((self.screen_w, self.screen_h))
        clock = pygame.time.Clock()

        self.fsm.force_start()

        running = True
        while running:
            # ── Event handling ──
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_ESCAPE:
                        running = False
                    elif event.key == pygame.K_SPACE:
                        self.paused = not self.paused
                    elif event.key == pygame.K_f:
                        self.use_fuzzy = not self.use_fuzzy
                    elif event.key in (pygame.K_PLUS, pygame.K_EQUALS, pygame.K_KP_PLUS):
                        self.sim_speed = min(10.0, self.sim_speed * 1.5)
                    elif event.key in (pygame.K_MINUS, pygame.K_KP_MINUS):
                        self.sim_speed = max(0.1, self.sim_speed / 1.5)
                    elif event.key == pygame.K_r:
                        self.reset()
                    elif event.key == pygame.K_g:
                        self.show_grid = not self.show_grid
                    elif event.key == pygame.K_t:
                        self.show_trails = not self.show_trails

            # ── Scroll zoom ──
            keys = pygame.key.get_pressed()
            if keys[pygame.K_UP]:
                self.camera_x += 2.0 / self.pixels_per_meter
            if keys[pygame.K_DOWN]:
                self.camera_x -= 2.0 / self.pixels_per_meter
            if keys[pygame.K_LEFT]:
                self.camera_y -= 2.0 / self.pixels_per_meter
            if keys[pygame.K_RIGHT]:
                self.camera_y += 2.0 / self.pixels_per_meter

            # Mouse wheel zoom
            for event in pygame.event.get(pygame.MOUSEWHEEL):
                if event.y > 0:
                    self.pixels_per_meter = min(20.0, self.pixels_per_meter * 1.15)
                elif event.y < 0:
                    self.pixels_per_meter = max(0.5, self.pixels_per_meter / 1.15)

            # ── Simulation steps ──
            if not self.paused and self.time < self.max_time and self.fsm.state != DroneState.COMPLETE:
                steps_per_frame = max(1, int(self.sim_speed * self.dt * self.fps))
                for _ in range(steps_per_frame):
                    self._step()
                    if self.fsm.state == DroneState.COMPLETE or self.time >= self.max_time:
                        break

            # Auto-follow camera (track midpoint between drones)
            mid_x = (self.blue.position[0] + self.red.position[0]) / 2
            mid_y = (self.blue.position[1] + self.red.position[1]) / 2
            self.camera_x += (mid_x - self.camera_x) * 0.05
            self.camera_y += (mid_y - self.camera_y) * 0.05

            # Auto-zoom based on inter-drone distance
            rng = compute_range(self.blue.position, self.red.position)
            desired_zoom = max(1.5, min(8.0, 300.0 / max(rng, 20)))
            self.pixels_per_meter += (desired_zoom - self.pixels_per_meter) * 0.03

            # ── Render ──
            screen.fill(DARK_BG)

            if self.show_grid:
                self._draw_grid(screen)

            self._draw_geofence(screen)
            self._draw_home_marker(screen)

            if self.show_trails:
                self._draw_trails(screen)

            self._draw_los_line(screen)
            self._draw_kill_ring(screen)
            self._draw_fov_cone(screen)
            self._draw_intercept_flash(screen)

            self._draw_drone(screen, self.blue.position, self.blue.yaw,
                             BLUE_BRIGHT, size=14, label="BLUE")
            self._draw_drone(screen, self.red.position, self.red.yaw
                             if hasattr(self.red, 'yaw') else 0.0,
                             RED_BRIGHT, size=12, label="RED")

            self._draw_hud(screen)
            self._draw_compass(screen)

            pygame.display.flip()
            clock.tick(self.fps)

        self.logger.finalise({
            'intercept': self.intercept_achieved,
            'intercept_time': self.intercept_time,
            'min_range': self.min_range,
            'duration': self.time,
            'transitions': self.fsm.transition_log,
        })
        pygame.quit()
