"""
Main simulation loop for autonomous multirotor pursuit & interception.

Supports BOTH guidance generations on the exact same common drone, sensor,
and FSM abstractions (`src.models`):
  - `algorithm='vedic'`   : IEEE SPACE 2026 conference controller (`src.vedic`)
  - `algorithm='vedic_x'` : IEEE T-AES extended controller (`src.vedic_x`)
and BOTH pursuer plants:
  - `dynamics='3dof'`     : `DroneDynamics` (`BasePursuerDrone`)
  - `dynamics='6dof'`     : `DroneDynamics6DOF` (`BasePursuerDrone`)
"""

from __future__ import annotations

import numpy as np

from .dynamics import TargetDrone
from .engine_config import DroneConfig
from .flight_logger import FlightLogger
from .fsm import DogfightFSM, DroneState
from .guidance_factory import (
    create_guidance_controller,
    create_pursuer_drone,
    create_sensor,
    normalize_algorithm_name,
)
from .utils import compute_closing_velocity, compute_range


class DogfightSimulation:
    """
    Complete engagement simulation engine supporting both `VEDIC` and `VEDIC-X`
    over shared `BasePursuerDrone`, `BaseTargetDrone`, `BaseSensor`, and `DogfightFSM`.
    """

    def __init__(self, config: dict | None = None):
        cfg = config or {}

        self.dt = float(cfg.get("dt", 0.05))
        self.max_time = float(cfg.get("max_time", 120.0))
        self.time = 0.0

        self.algorithm = normalize_algorithm_name(cfg.get("algorithm", "vedic_x"))
        self.dynamics_mode = str(cfg.get("dynamics", "3dof")).lower()

        # Airframe config (shared when 6-DOF is selected or custom overrides passed)
        blue_cfg_raw = cfg.get("blue_config", None)
        if isinstance(blue_cfg_raw, dict):
            self.drone_cfg = DroneConfig.from_dict(blue_cfg_raw)
        elif isinstance(blue_cfg_raw, DroneConfig):
            self.drone_cfg = blue_cfg_raw
        else:
            self.drone_cfg = DroneConfig.default_blue()

        if "blue_max_speed" in cfg:
            self.drone_cfg.max_speed = float(cfg["blue_max_speed"])

        # Guidance controller (`VEDICController` or `VEDICXController`)
        self.controller = create_guidance_controller(
            algorithm=self.algorithm,
            drone_cfg=self.drone_cfg,
            overrides=cfg.get("guidance_overrides", None),
        )
        self.vedic = self.controller       # backward-compatible alias
        self.vedic_cfg = self.controller.cfg

        # Pursuer (`DroneDynamics` or `DroneDynamics6DOF` -> both `BasePursuerDrone`)
        blue_start = np.asarray(cfg.get("blue_start", [0.0, 0.0, 0.0]), dtype=float)
        self.blue_drone = create_pursuer_drone(
            dynamics_mode=self.dynamics_mode,
            initial_pos=blue_start,
            initial_yaw=0.0,
            drone_cfg=self.drone_cfg,
            max_speed=self.vedic_cfg.max_speed,
            max_climb_rate=self.vedic_cfg.max_climb_rate,
            response_time=float(cfg.get("response_time", 0.10)),
        )

        # Target (`TargetDrone` -> `BaseTargetDrone`)
        red_start = np.asarray(cfg.get("red_start", [80.0, 30.0, -20.0]), dtype=float)
        self.red_drone = TargetDrone(
            initial_pos=red_start,
            pattern=cfg.get("target_pattern", "figure8"),
            speed=float(cfg.get("red_speed", 6.0)),
            pattern_radius=float(cfg.get("pattern_radius", 40.0)),
            altitude=float(cfg.get("target_altitude", 20.0)),
        )

        # Shared FSM & Omnidirectional Sensor
        fsm_cfg = dict(cfg.get("fsm_config", {}))
        if "kill_radius" in cfg:
            fsm_cfg["kill_radius"] = float(cfg["kill_radius"])
        self.fsm = DogfightFSM(fsm_cfg)
        self.sensor = create_sensor(
            algorithm=self.algorithm,
            controller=self.controller,
            overrides=cfg.get("sensor_overrides", None),
        )

        # Telemetry history
        self.log = {
            "time": [],
            "blue_pos": [],
            "blue_vel": [],
            "blue_yaw": [],
            "red_pos": [],
            "red_vel": [],
            "state": [],
            "range": [],
            "detection": [],
            "cmd_vx": [],
            "cmd_vy": [],
            "cmd_vz": [],
            "cmd_yaw_rate": [],
            "los_angle": [],
            "kalman_pos": [],
            "tti": [],
        }

        self.intercept_achieved = False
        self.intercept_time = None
        self.min_range = float("inf")
        self.min_range_time = None

        self.logger = FlightLogger(
            mission_id=cfg.get("mission_id", None),
            output_dir=cfg.get("log_dir", None),
        )

    def run(self, verbose: bool = True) -> dict:
        """Execute a complete simulation episode."""
        algo_label = "VEDIC-X (T-AES)" if self.algorithm == "vedic_x" else "VEDIC (SPACE 2026)"
        if verbose:
            print("=" * 64)
            print(f"AUTONOMOUS MULTIROTOR PURSUIT — {algo_label} [{self.dynamics_mode.upper()}]")
            print("=" * 64)
            print(f"Blue start:  {self.blue_drone.position}")
            print(f"Red start:   {self.red_drone.position}")
            print(f"Red pattern: {self.red_drone.pattern} ({self.red_drone.speed:.1f} m/s)")
            print(f"Time step:   {self.dt}s ({1.0/self.dt:.0f} Hz)")
            print(f"Max time:    {self.max_time}s")
            print(f"Cap radius:  {self.fsm.kill_radius:.1f}m")
            print("-" * 64)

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
                    self.time, rng, self.blue_drone.position, self.red_drone.position
                )
                if verbose:
                    print(f"\n*** INTERCEPT at t={self.time:.2f}s, range={rng:.2f}m ***\n")

            if verbose and step % 200 == 0:
                print(
                    f"  t={self.time:6.1f}s | State: {self.fsm.state.name:8s} | "
                    f"Range: {rng:6.1f}m | Blue speed: {self.blue_drone.speed:.1f}m/s"
                )

            if self.fsm.state == DroneState.COMPLETE:
                break

            self.time += self.dt

        if verbose:
            print("-" * 64)
            print("SIMULATION COMPLETE")
            print(f"  Algorithm:       {algo_label}")
            print(f"  Dynamics:        {self.dynamics_mode.upper()}")
            print(f"  Duration:        {self.time:.1f}s")
            print(f"  Intercept:       {'YES' if self.intercept_achieved else 'NO'}")
            if self.intercept_achieved:
                print(f"  Intercept time:  {self.intercept_time:.2f}s")
            print(f"  Min range:       {self.min_range:.2f}m at t={self.min_range_time:.2f}s")
            print(f"  FSM transitions: {len(self.fsm.transition_log)}")
            for tr in self.fsm.transition_log:
                print(f"    {tr['from']:10s} -> {tr['to']:10s}")
            print("=" * 64)

        result = {
            "algorithm": self.algorithm,
            "dynamics": self.dynamics_mode,
            "intercept": self.intercept_achieved,
            "intercept_time": self.intercept_time,
            "min_range": self.min_range,
            "min_range_time": self.min_range_time,
            "duration": self.time,
            "transitions": self.fsm.transition_log,
            "log": self.log,
        }

        self.logger.finalise(result)
        return result

    def _step(self) -> None:
        """Execute one OODA loop step."""
        # 1. OBSERVE
        det = self.sensor.detect(
            self.blue_drone.position,
            self.blue_drone.velocity,
            self.red_drone.position,
            self.red_drone.velocity,
            self.dt,
        )

        # 2. DECIDE (FSM)
        true_range = compute_range(self.blue_drone.position, self.red_drone.position)
        sensor_data = {
            "altitude": self.blue_drone.altitude,
            "position": self.blue_drone.position,
            "target_visible": det["detected"],
            "target_range": true_range,
            "target_confidence": det["confidence"],
            "battery_percent": 80.0,
            "distance_from_home": self.blue_drone.distance_from_home,
            "arm_command": True,
        }
        action = self.fsm.update(self.dt, sensor_data)

        # 3. ORIENT + ACT (`VEDICController` or `VEDICXController`)
        if det["detected"]:
            meas_pos = det["target_pos"]
            meas_vel = det["target_vel"]
        elif self.algorithm == "vedic":
            # Conference fallback when uninitialized
            meas_pos = self.red_drone.position
            meas_vel = self.red_drone.velocity
        else:
            # VEDIC-X coasts cleanly on internal CA-KF state during dropouts!
            meas_pos = None
            meas_vel = None

        cmd = self.controller.compute(
            blue_pos=self.blue_drone.position,
            blue_vel=self.blue_drone.velocity,
            blue_yaw=self.blue_drone.yaw,
            target_pos=meas_pos,
            target_vel=meas_vel,
            dt=self.dt,
            fsm_state=action["mode"],
            target_detected=det["detected"],
            sigma_pos=det.get("sigma_pos", None),
            home_pos=self.blue_drone.home_position,
        )

        cmd_vx = cmd["vx"]
        cmd_vy = cmd["vy"]
        cmd_vz = cmd["vz"]
        cmd_yaw = cmd["yaw_rate"]

        # 4. Plant integration (shared `BasePursuerDrone` & `BaseTargetDrone` contracts)
        self.blue_drone.update(self.dt, cmd_vx, cmd_vy, cmd_vz, cmd_yaw)
        self.red_drone.update(self.dt, pursuer_pos=self.blue_drone.position)

        est_p = self.controller.get_telemetry().get("target_pos_est")
        if est_p is not None:
            tracked_pos = np.asarray(est_p, dtype=float)
        elif det["detected"] and det["target_pos"] is not None:
            tracked_pos = det["target_pos"].copy()
        else:
            tracked_pos = np.zeros(3)

        # 5. Telemetry log
        self.log["time"].append(self.time)
        self.log["blue_pos"].append(self.blue_drone.position.copy())
        self.log["blue_vel"].append(self.blue_drone.velocity.copy())
        self.log["blue_yaw"].append(self.blue_drone.yaw)
        self.log["red_pos"].append(self.red_drone.position.copy())
        self.log["red_vel"].append(self.red_drone.velocity.copy())
        self.log["state"].append(self.fsm.state.name)
        self.log["range"].append(true_range)
        self.log["detection"].append(det["detected"])
        self.log["cmd_vx"].append(cmd_vx)
        self.log["cmd_vy"].append(cmd_vy)
        self.log["cmd_vz"].append(cmd_vz)
        self.log["cmd_yaw_rate"].append(cmd_yaw)
        self.log["kalman_pos"].append(tracked_pos)
        self.log["tti"].append(cmd["tti"])

        closing = compute_closing_velocity(
            self.blue_drone.position,
            self.blue_drone.velocity,
            self.red_drone.position,
            self.red_drone.velocity,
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
            guidance_mode=f"{self.algorithm}_{cmd['mode']}",
            cmd_vx=cmd_vx,
            cmd_vy=cmd_vy,
            cmd_vz=cmd_vz,
            cmd_yaw_rate=cmd_yaw,
            target_visible=det["detected"],
            target_range_est=det["range"],
            kalman_pos=tracked_pos if det["detected"] else None,
            closing_velocity=closing,
        )
