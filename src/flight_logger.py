"""
Flight Data Logger for autonomous drone dogfight simulations.

Records timestamped telemetry, FSM events, guidance commands, and
engagement metrics to CSV and JSON files. Supports both real-time
streaming (visual sim) and post-run export (batch sim).

Output files (saved to ./flight_logs/<mission_id>/):
  - telemetry.csv     : Per-tick flight data (positions, velocities, etc.)
  - events.json       : FSM transitions, detections, intercepts
  - summary.json      : Mission summary and key statistics
"""

import os
import csv
import json
import time
from datetime import datetime
from pathlib import Path
import numpy as np


class FlightLogger:
    """
    Comprehensive flight data recorder.

    Usage:
        logger = FlightLogger(mission_id="sim_001")
        # ... each simulation tick:
        logger.log_tick(t, blue_state, red_state, fsm_state, cmds, detection)
        # ... on events:
        logger.log_event("TARGET_DETECTED", t, details={...})
        # ... at end:
        logger.finalise(results_dict)
    """

    def __init__(self, mission_id: str = None, output_dir: str = None):
        """
        Args:
            mission_id: Unique identifier for this mission (auto-generated if None).
            output_dir: Root directory for logs. Defaults to ./flight_logs.
        """
        if mission_id is None:
            mission_id = datetime.now().strftime("mission_%Y%m%d_%H%M%S")

        root = output_dir or os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
            "flight_logs"
        )
        self.log_dir = os.path.join(root, mission_id)
        os.makedirs(self.log_dir, exist_ok=True)

        self.mission_id = mission_id
        self.start_wall = time.time()
        self.start_iso = datetime.now().isoformat()

        # ── Telemetry CSV ──
        self._telem_path = os.path.join(self.log_dir, "telemetry.csv")
        self._telem_file = open(self._telem_path, "w", newline="")
        self._telem_writer = csv.writer(self._telem_file)
        self._telem_writer.writerow([
            "sim_time",
            "blue_x", "blue_y", "blue_z", "blue_vx", "blue_vy", "blue_vz",
            "blue_yaw", "blue_speed", "blue_altitude",
            "red_x", "red_y", "red_z", "red_vx", "red_vy", "red_vz",
            "range",
            "fsm_state", "guidance_mode",
            "cmd_vx", "cmd_vy", "cmd_vz", "cmd_yaw_rate",
            "target_visible", "target_range_est",
            "kalman_x", "kalman_y", "kalman_z",
            "closing_velocity",
        ])

        # ── Event log ──
        self._events: list[dict] = []

        # ── Stats accumulators ──
        self._tick_count = 0
        self._detection_count = 0
        self._state_durations: dict[str, float] = {}
        self._prev_state: str | None = None
        self._prev_state_start: float = 0.0
        self._last_sim_time: float = 0.0
        self._min_range = float("inf")
        self._min_range_time = 0.0

    # ──────────────────────────────────────────
    #  Per-tick logging
    # ──────────────────────────────────────────

    def log_tick(
        self,
        sim_time: float,
        blue_pos: np.ndarray,
        blue_vel: np.ndarray,
        blue_yaw: float,
        blue_speed: float,
        blue_altitude: float,
        red_pos: np.ndarray,
        red_vel: np.ndarray,
        rng: float,
        fsm_state: str,
        guidance_mode: str,
        cmd_vx: float,
        cmd_vy: float,
        cmd_vz: float,
        cmd_yaw_rate: float,
        target_visible: bool,
        target_range_est: float,
        kalman_pos: np.ndarray = None,
        closing_velocity: float = 0.0,
    ):
        """Write one row of telemetry."""
        kp = kalman_pos if kalman_pos is not None else np.zeros(3)

        self._telem_writer.writerow([
            f"{sim_time:.4f}",
            f"{blue_pos[0]:.3f}", f"{blue_pos[1]:.3f}", f"{blue_pos[2]:.3f}",
            f"{blue_vel[0]:.3f}", f"{blue_vel[1]:.3f}", f"{blue_vel[2]:.3f}",
            f"{blue_yaw:.4f}", f"{blue_speed:.3f}", f"{blue_altitude:.3f}",
            f"{red_pos[0]:.3f}", f"{red_pos[1]:.3f}", f"{red_pos[2]:.3f}",
            f"{red_vel[0]:.3f}", f"{red_vel[1]:.3f}", f"{red_vel[2]:.3f}",
            f"{rng:.3f}",
            fsm_state, guidance_mode,
            f"{cmd_vx:.3f}", f"{cmd_vy:.3f}", f"{cmd_vz:.3f}",
            f"{cmd_yaw_rate:.4f}",
            int(target_visible), f"{target_range_est:.3f}",
            f"{kp[0]:.3f}", f"{kp[1]:.3f}", f"{kp[2]:.3f}",
            f"{closing_velocity:.3f}",
        ])

        self._tick_count += 1
        if target_visible:
            self._detection_count += 1

        # Track state durations
        if fsm_state != self._prev_state:
            if self._prev_state is not None:
                dur = sim_time - self._prev_state_start
                self._state_durations[self._prev_state] = (
                    self._state_durations.get(self._prev_state, 0.0) + dur
                )
            self._prev_state = fsm_state
            self._prev_state_start = sim_time

        self._last_sim_time = sim_time

        # Track min range
        if rng < self._min_range:
            self._min_range = rng
            self._min_range_time = sim_time

    # ──────────────────────────────────────────
    #  Event logging
    # ──────────────────────────────────────────

    def log_event(self, event_type: str, sim_time: float,
                  details: dict = None):
        """Record a discrete event (FSM transition, intercept, detection, etc.)."""
        entry = {
            "event": event_type,
            "sim_time": round(sim_time, 4),
            "wall_time": round(time.time() - self.start_wall, 3),
        }
        if details:
            entry["details"] = details
        self._events.append(entry)

    def log_fsm_transition(self, sim_time: float, from_state: str,
                           to_state: str, reason: str = ""):
        """Convenience: log an FSM state transition."""
        self.log_event("FSM_TRANSITION", sim_time, {
            "from": from_state,
            "to": to_state,
            "reason": reason,
        })

    def log_intercept(self, sim_time: float, rng: float,
                      blue_pos: np.ndarray, red_pos: np.ndarray):
        """Log a successful intercept."""
        self.log_event("INTERCEPT", sim_time, {
            "range": round(rng, 3),
            "blue_pos": [round(float(v), 3) for v in blue_pos],
            "red_pos": [round(float(v), 3) for v in red_pos],
        })

    # ──────────────────────────────────────────
    #  Finalisation
    # ──────────────────────────────────────────

    def finalise(self, results: dict = None):
        """
        Flush all data and write summary files.

        Args:
            results: Optional results dict from simulation.run()
        """
        # Close last state duration
        if self._prev_state is not None:
            dur = self._last_sim_time - self._prev_state_start
            self._state_durations[self._prev_state] = (
                self._state_durations.get(self._prev_state, 0.0) + dur
            )

        # Flush telemetry
        self._telem_file.flush()
        self._telem_file.close()

        # ── Events JSON ──
        events_path = os.path.join(self.log_dir, "events.json")
        with open(events_path, "w") as f:
            json.dump(self._events, f, indent=2)

        # ── Summary JSON ──
        summary = {
            "mission_id": self.mission_id,
            "start_time": self.start_iso,
            "wall_duration_s": round(time.time() - self.start_wall, 2),
            "total_ticks": self._tick_count,
            "total_detections": self._detection_count,
            "detection_rate": round(
                self._detection_count / max(self._tick_count, 1), 4
            ),
            "min_range_m": round(self._min_range, 3),
            "min_range_time_s": round(self._min_range_time, 3),
            "state_durations_s": {
                k: round(v, 3) for k, v in self._state_durations.items()
            },
            "num_events": len(self._events),
        }

        if results:
            summary["intercept"] = results.get("intercept", False)
            summary["intercept_time_s"] = results.get("intercept_time")
            summary["sim_duration_s"] = results.get("duration")
            summary["fsm_transitions"] = results.get("transitions", [])

        summary_path = os.path.join(self.log_dir, "summary.json")
        with open(summary_path, "w") as f:
            json.dump(summary, f, indent=2)

        print(f"[FlightLogger] Logs saved to: {self.log_dir}")
        print(f"  telemetry.csv  ({self._tick_count} rows)")
        print(f"  events.json    ({len(self._events)} events)")
        print(f"  summary.json")

        return self.log_dir
