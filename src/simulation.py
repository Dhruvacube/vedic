"""
Main simulation loop for the autonomous drone dogfight.

Integrates all subsystems:
  - FSM (decision making)
  - Camera Model (visual detection)
  - Kalman Filter (state estimation)
  - Guidance Laws (PN / Pure Pursuit)
  - IBVS (visual servoing)
  - Drone Dynamics (physics)

Runs a complete Blue vs Red engagement scenario.
"""

import numpy as np
from .drone_dynamics import DroneDynamics, TargetDrone
from .fsm import DogfightFSM, DroneState
from .camera_model import CameraModel
from .kalman_filter import KalmanFilter3D
from .guidance import ProportionalNavigation, PurePursuitGuidance, AugmentedProportionalNavigation
from .visual_servoing import VisualServoController
from .flight_logger import FlightLogger
from .utils import compute_range, body_to_inertial, inertial_to_body, wrap_angle, compute_closing_velocity


class DogfightSimulation:
    """
    Complete dogfight simulation engine.
    
    Scenario: Blue Team hunter drone intercepts Red Team target drone.
    """
    
    def __init__(self, config: dict = None):
        """
        Args:
            config: Simulation configuration overrides
        """
        cfg = config or {}
        
        self.dt = cfg.get('dt', 0.05)  # 20Hz loop (Sec 2.1)
        self.max_time = cfg.get('max_time', 120.0)  # Max sim time (seconds)
        self.time = 0.0
        
        # --- Blue Team (Hunter) ---
        blue_start = np.array(cfg.get('blue_start', [0.0, 0.0, 0.0]))
        self.blue_drone = DroneDynamics(
            initial_pos=blue_start,
            initial_yaw=0.0,
            max_speed=cfg.get('blue_max_speed', 20.0),
            max_climb_rate=8.0,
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
        self.camera = CameraModel(
            target_physical_width=cfg.get('target_width', 1.0)
        )
        self.kalman = KalmanFilter3D(dt=self.dt)
        self.pn_guidance = AugmentedProportionalNavigation(
            nav_constant=cfg.get('nav_constant', 5.0),
            pursuit_speed=cfg.get('pursuit_speed', 15.0)
        )
        self.pp_guidance = PurePursuitGuidance(
            pursuit_speed=cfg.get('pursuit_speed', 15.0)
        )
        self.ibvs = VisualServoController()
        
        # --- Data Recording ---
        self.log = {
            'time': [],
            'blue_pos': [],
            'blue_vel': [],
            'blue_yaw': [],
            'red_pos': [],
            'red_vel': [],
            'state': [],
            'range': [],
            'los_angle': [],
            'detection': [],
            'kalman_pos': [],
            'cmd_vx': [],
            'cmd_vy': [],
            'cmd_vz': [],
            'cmd_yaw_rate': [],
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
        """
        Execute the full simulation.
        
        Args:
            verbose: Print status updates
            
        Returns:
            Dictionary with simulation results and recorded data
        """
        if verbose:
            print("=" * 60)
            print("AUTONOMOUS DRONE DOGFIGHT SIMULATION")
            print("=" * 60)
            print(f"Blue start: {self.blue_drone.position}")
            print(f"Red start:  {self.red_drone.position}")
            print(f"Red pattern: {self.red_drone.pattern}")
            print(f"Time step:  {self.dt}s ({1/self.dt:.0f} Hz)")
            print(f"Max time:   {self.max_time}s")
            print("-" * 60)
        
        # Force-start the mission
        self.fsm.force_start()
        
        step = 0
        while self.time < self.max_time:
            self._step()
            step += 1
            
            # Check for intercept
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
            
            # Status updates
            if verbose and step % 200 == 0:
                print(f"  t={self.time:6.1f}s | State: {self.fsm.state.name:8s} | "
                      f"Range: {rng:6.1f}m | Blue speed: {self.blue_drone.speed:.1f}m/s")
            
            # End if mission complete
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
        
        # Finalise flight log
        self.logger.finalise(result)
        
        return result
    
    def _step(self):
        """Execute one simulation step (one OODA loop iteration)."""
        
        # ============================================================
        # PHASE 1: OBSERVE - Get visual detection from camera
        # ============================================================
        rel_target_body = self.blue_drone.get_body_frame_relative(self.red_drone.position)
        detection = self.camera.project_to_image(rel_target_body)
        
        # ============================================================
        # PHASE 2: ORIENT - Update Kalman filter with detection
        # ============================================================
        if detection['visible']:
            # Convert image-based range estimate to 3D position estimate
            # Use LOS direction from camera + estimated range
            estimated_range = detection['range_est']
            los_direction = rel_target_body / np.linalg.norm(rel_target_body)
            estimated_pos_body = los_direction * estimated_range
            
            # Convert to inertial frame
            estimated_pos_inertial = (
                self.blue_drone.position + 
                body_to_inertial(estimated_pos_body, self.blue_drone.yaw)
            )
            
            # Update Kalman filter
            if not self.kalman.initialized:
                self.kalman.initialize(estimated_pos_inertial)
            else:
                self.kalman.predict(self.dt)
                self.kalman.update(estimated_pos_inertial)
        else:
            # No detection - Kalman filter coasts (Sec 3.3)
            if self.kalman.initialized:
                self.kalman.predict(self.dt)
        
        # ============================================================
        # PHASE 3: DECIDE - FSM state transition
        # ============================================================
        true_range = compute_range(self.blue_drone.position, self.red_drone.position)
        
        sensor_data = {
            'altitude': self.blue_drone.altitude,
            'position': self.blue_drone.position,
            'target_visible': detection['visible'],
            'target_range': detection.get('range_est', float('inf')) if detection['visible'] else float('inf'),
            'target_confidence': 0.85 if detection['visible'] else 0.0,
            'battery_percent': 80.0,
            'distance_from_home': self.blue_drone.distance_from_home,
            'arm_command': True  # Auto-arm for simulation
        }
        
        action = self.fsm.update(self.dt, sensor_data)
        
        # ============================================================
        # PHASE 4: ACT - Generate and apply velocity commands
        # ============================================================
        cmd_vx, cmd_vy, cmd_vz, cmd_yaw_rate = 0.0, 0.0, 0.0, 0.0
        
        if action['mode'] == 'takeoff':
            cmd_vz = action['vz']
            
        elif action['mode'] == 'search':
            cmd_yaw_rate = action['yaw_rate']
            
        elif action['mode'] == 'track':
            # PRIMARY: Use PN guidance for lead-angle intercept (Sec 4.1.2)
            # PN computes velocity in inertial frame using LOS rate
            if self.kalman.initialized and not self.kalman.is_track_lost:
                target_est_pos = self.kalman.position
                target_est_vel = self.kalman.velocity
                
                vel_cmd = self.pn_guidance.compute(
                    self.blue_drone.position, self.blue_drone.velocity,
                    target_est_pos, target_est_vel, self.dt
                )
                
                # Convert PN inertial velocity to body frame
                vel_body = inertial_to_body(vel_cmd, self.blue_drone.yaw)
                cmd_vx = vel_body[0]
                cmd_vy = vel_body[1]
                cmd_vz = vel_body[2]
                
                # Use IBVS yaw control to keep target centered in camera
                if detection['visible']:
                    ibvs_cmd = self.ibvs.compute(detection, self.dt)
                    cmd_yaw_rate = ibvs_cmd['yaw_rate']
                else:
                    # Coast: yaw toward Kalman-estimated target position
                    target_dir = target_est_pos - self.blue_drone.position
                    desired_yaw = np.arctan2(target_dir[1], target_dir[0])
                    yaw_error = wrap_angle(desired_yaw - self.blue_drone.yaw)
                    cmd_yaw_rate = np.clip(yaw_error * 2.0, -np.radians(60), np.radians(60))
            else:
                # Fully lost - revert to search yaw
                cmd_yaw_rate = self.fsm.search_yaw_rate
                
        elif action['mode'] == 'engage':
            # Terminal engagement: max forward speed toward target
            if self.kalman.initialized:
                target_est_pos = self.kalman.position
                direction = target_est_pos - self.blue_drone.position
                dist = np.linalg.norm(direction)
                if dist > 0.1:
                    direction_norm = direction / dist
                    vel_cmd = direction_norm * self.blue_drone.max_speed
                    vel_body = inertial_to_body(vel_cmd, self.blue_drone.yaw)
                    cmd_vx = vel_body[0]
                    cmd_vy = vel_body[1]
                    cmd_vz = vel_body[2]
            
        elif action['mode'] == 'rtl':
            # Return to launch
            direction = self.blue_drone.home_position - self.blue_drone.position
            dist = np.linalg.norm(direction)
            if dist > 1.0:
                vel_cmd = (direction / dist) * 5.0
                vel_body = inertial_to_body(vel_cmd, self.blue_drone.yaw)
                cmd_vx = vel_body[0]
                cmd_vy = vel_body[1]
                cmd_vz = vel_body[2]
        
        # Apply commands to blue drone
        self.blue_drone.update(self.dt, cmd_vx, cmd_vy, cmd_vz, cmd_yaw_rate)
        
        # Update red drone (autonomous target)
        self.red_drone.update(self.dt)
        
        # ============================================================
        # Record data
        # ============================================================
        self.log['time'].append(self.time)
        self.log['blue_pos'].append(self.blue_drone.position.copy())
        self.log['blue_vel'].append(self.blue_drone.velocity.copy())
        self.log['blue_yaw'].append(self.blue_drone.yaw)
        self.log['red_pos'].append(self.red_drone.position.copy())
        self.log['red_vel'].append(self.red_drone.velocity.copy())
        self.log['state'].append(self.fsm.state.name)
        self.log['range'].append(true_range)
        self.log['detection'].append(detection['visible'])
        self.log['cmd_vx'].append(cmd_vx)
        self.log['cmd_vy'].append(cmd_vy)
        self.log['cmd_vz'].append(cmd_vz)
        self.log['cmd_yaw_rate'].append(cmd_yaw_rate)
        
        kalman_pos = self.kalman.position.copy() if self.kalman.initialized else np.zeros(3)
        
        if self.kalman.initialized:
            self.log['kalman_pos'].append(kalman_pos)
        else:
            self.log['kalman_pos'].append(np.zeros(3))
        
        # ── Flight Logger ──
        closing_vel = compute_closing_velocity(
            self.blue_drone.position, self.blue_drone.velocity,
            self.red_drone.position, self.red_drone.velocity
        )
        self.logger.log_tick(
            sim_time=self.time,
            blue_pos=self.blue_drone.position,
            blue_vel=self.blue_drone.velocity,
            blue_yaw=self.blue_drone.yaw,
            blue_speed=self.blue_drone.speed,
            blue_altitude=self.blue_drone.altitude,
            red_pos=self.red_drone.position,
            red_vel=self.red_drone.velocity,
            rng=true_range,
            fsm_state=self.fsm.state.name,
            guidance_mode=action['mode'],
            cmd_vx=cmd_vx, cmd_vy=cmd_vy, cmd_vz=cmd_vz,
            cmd_yaw_rate=cmd_yaw_rate,
            target_visible=detection['visible'],
            target_range_est=detection.get('range_est', 0.0),
            kalman_pos=kalman_pos,
            closing_velocity=closing_vel,
        )
