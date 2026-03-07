"""
Main simulation loop for the autonomous drone dogfight.

Integrates all subsystems via centralized VEDIC algorithm:
  - FSM (decision making)
  - Omnidirectional Sensor (GPS-denied detection)
  - VEDIC Intercept Algorithm (central guidance)
  - Drone Dynamics (physics)
  - Flight Logger (telemetry)

Runs a complete Blue vs Red engagement scenario.
"""

import numpy as np
from .dynamics import DroneDynamics, TargetDrone
from .fsm import DogfightFSM, DroneState
from .vedic import VEDICController, VEDICConfig, OmniSensor
from .flight_logger import FlightLogger
from .utils import compute_range, compute_closing_velocity


class DogfightSimulation:
    """
    Complete dogfight simulation engine.

    Scenario: Blue Team hunter drone intercepts Red Team target drone.
    Uses centralized VEDIC algorithm for all guidance.
    """

    def __init__(self, config: dict = None):
        cfg = config or {}

        self.dt = cfg.get('dt', 0.05)
        self.max_time = cfg.get('max_time', 120.0)
        self.time = 0.0

        # --- Drone Config ---
        self.vedic_cfg = VEDICConfig()

        # --- Blue Team (Hunter) ---
        blue_start = np.array(cfg.get('blue_start', [0.0, 0.0, 0.0]))
        self.blue_drone = DroneDynamics(
            initial_pos=blue_start,
            initial_yaw=0.0,
            max_speed=self.vedic_cfg.max_speed,
            max_climb_rate=self.vedic_cfg.max_climb_rate,
            response_time=0.10
        )

        # --- Red Team (Target) ---
        red_start = np.array(cfg.get('red_start', [80.0, 30.0, -20.0]))
        self.red_drone = TargetDrone(
            initial_pos=red_start,
            pattern=cfg.get('target_pattern', 'figure8'),
            speed=cfg.get('red_speed', 6.0),
            pattern_radius=cfg.get('pattern_radius', 40.0),
            altitude=cfg.get('target_altitude', 20.0)
        )

        # --- Subsystems ---
        self.fsm = DogfightFSM(cfg.get('fsm_config', {}))
        self.sensor = OmniSensor(config=self.vedic_cfg)
        self.vedic = VEDICController(config=self.vedic_cfg)

        # --- Data Recording ---
        self.log = {
            'time': [], 'blue_pos': [], 'blue_vel': [], 'blue_yaw': [],
            'red_pos': [], 'red_vel': [], 'state': [], 'range': [],
            'detection': [], 'cmd_vx': [], 'cmd_vy': [], 'cmd_vz': [],
            'cmd_yaw_rate': [], 'los_angle': [], 'kalman_pos': [],
        }

        # Results
        self.intercept_achieved = False
        self.intercept_time = None
        self.min_range = float('inf')
        self.min_range_time = None

        # --- Flight Logger ---
        self.logger = FlightLogger(
            mission_id=cfg.get('mission_id', None),
            output_dir=cfg.get('log_dir', None)
        )

    def run(self, verbose: bool = True) -> dict:
        """Execute the full simulation."""
        if verbose:
            print("=" * 60)
            print("AUTONOMOUS DRONE DOGFIGHT — VEDIC Algorithm")
            print("=" * 60)
            print(f"Blue start: {self.blue_drone.position}")
            print(f"Red start:  {self.red_drone.position}")
            print(f"Red pattern: {self.red_drone.pattern}")
            print(f"Time step:  {self.dt}s ({1/self.dt:.0f} Hz)")
            print(f"Max time:   {self.max_time}s")
            print(f"Kill radius: {self.fsm.kill_radius:.0f}m")
            print("-" * 60)

        self.fsm.force_start()

        step = 0
        while self.time < self.max_time:
            self._step()
            step += 1

            rng = compute_range(self.blue_drone.position, self.red_drone.position)
            if rng < self.min_range:
                self.min_range = rng
                self.min_range_time = self.time

            if rng < self.fsm.kill_radius and not self.intercept_achieved:
                self.intercept_achieved = True
                self.intercept_time = self.time
                self.logger.log_intercept(
                    self.time, rng,
                    self.blue_drone.position, self.red_drone.position
                )
                if verbose:
                    print(f"\n*** INTERCEPT at t={self.time:.1f}s, range={rng:.1f}m ***\n")

            if verbose and step % 200 == 0:
                print(f"  t={self.time:6.1f}s | State: {self.fsm.state.name:8s} | "
                      f"Range: {rng:6.1f}m | Blue speed: {self.blue_drone.speed:.1f}m/s")

            if self.fsm.state == DroneState.COMPLETE:
                break

            self.time += self.dt

        if verbose:
            print("-" * 60)
            print("SIMULATION COMPLETE")
            print(f"  Duration:        {self.time:.1f}s")
            print(f"  Intercept:       {'YES' if self.intercept_achieved else 'NO'}")
            if self.intercept_achieved:
                print(f"  Intercept time:  {self.intercept_time:.1f}s")
            print(f"  Min range:       {self.min_range:.2f}m at t={self.min_range_time:.1f}s")
            print(f"  FSM transitions: {len(self.fsm.transition_log)}")
            for t in self.fsm.transition_log:
                print(f"    {t['from']:10s} -> {t['to']:10s}")
            print("=" * 60)

        result = {
            'intercept': self.intercept_achieved,
            'intercept_time': self.intercept_time,
            'min_range': self.min_range,
            'min_range_time': self.min_range_time,
            'duration': self.time,
            'transitions': self.fsm.transition_log,
            'log': self.log
        }

        self.logger.finalise(result)
        return result

    def _step(self):
        """Execute one simulation step — centralized VEDIC guidance."""

        # ── OBSERVE — Omnidirectional sensor (GPS-denied) ──
        det = self.sensor.detect(
            self.blue_drone.position, self.blue_drone.velocity,
            self.red_drone.position, self.red_drone.velocity, self.dt
        )

        # ── DECIDE — FSM state transition ──
        true_range = compute_range(self.blue_drone.position, self.red_drone.position)
        sensor_data = {
            'altitude': self.blue_drone.altitude,
            'position': self.blue_drone.position,
            'target_visible': det['detected'],
            'target_range': true_range,  # Always true range for kill check
            'target_confidence': det['confidence'],
            'battery_percent': 80.0,
            'distance_from_home': self.blue_drone.distance_from_home,
            'arm_command': True
        }
        action = self.fsm.update(self.dt, sensor_data)

        # ── ACT — VEDIC central algorithm ──
        if det['detected']:
            target_pos = det['target_pos']
            target_vel = det['target_vel']
        else:
            # Fallback: use true position (simulates residual track)
            target_pos = self.red_drone.position
            target_vel = self.red_drone.velocity

        vedic_cmd = self.vedic.compute(
            blue_pos=self.blue_drone.position,
            blue_vel=self.blue_drone.velocity,
            blue_yaw=self.blue_drone.yaw,
            target_pos=target_pos,
            target_vel=target_vel,
            dt=self.dt,
            fsm_state=action['mode'],
        )

        cmd_vx = vedic_cmd['vx']
        cmd_vy = vedic_cmd['vy']
        cmd_vz = vedic_cmd['vz']
        cmd_yaw = vedic_cmd['yaw_rate']

        # Apply commands
        self.blue_drone.update(self.dt, cmd_vx, cmd_vy, cmd_vz, cmd_yaw)
        self.red_drone.update(self.dt)

        # ── Record ──
        self.log['time'].append(self.time)
        self.log['blue_pos'].append(self.blue_drone.position.copy())
        self.log['blue_vel'].append(self.blue_drone.velocity.copy())
        self.log['blue_yaw'].append(self.blue_drone.yaw)
        self.log['red_pos'].append(self.red_drone.position.copy())
        self.log['red_vel'].append(self.red_drone.velocity.copy())
        self.log['state'].append(self.fsm.state.name)
        self.log['range'].append(true_range)
        self.log['detection'].append(det['detected'])
        self.log['cmd_vx'].append(cmd_vx)
        self.log['cmd_vy'].append(cmd_vy)
        self.log['cmd_vz'].append(cmd_vz)
        self.log['cmd_yaw_rate'].append(cmd_yaw)
        self.log['kalman_pos'].append(target_pos.copy() if det['detected'] else np.zeros(3))

        # ── Flight Logger ──
        closing = compute_closing_velocity(
            self.blue_drone.position, self.blue_drone.velocity,
            self.red_drone.position, self.red_drone.velocity
        )
        self.logger.log_tick(
            sim_time=self.time,
            blue_pos=self.blue_drone.position, blue_vel=self.blue_drone.velocity,
            blue_yaw=self.blue_drone.yaw, blue_speed=self.blue_drone.speed,
            blue_altitude=self.blue_drone.altitude,
            red_pos=self.red_drone.position, red_vel=self.red_drone.velocity,
            rng=true_range, fsm_state=self.fsm.state.name,
            guidance_mode=f'vedic_{vedic_cmd["mode"]}',
            cmd_vx=cmd_vx, cmd_vy=cmd_vy, cmd_vz=cmd_vz,
            cmd_yaw_rate=cmd_yaw,
            target_visible=det['detected'],
            target_range_est=det['range'],
            kalman_pos=target_pos if det['detected'] else None,
            closing_velocity=closing,
        )
