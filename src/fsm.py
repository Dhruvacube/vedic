"""
Finite State Machine (FSM) for autonomous drone dogfight.

Implements 5 states as defined in Section 5.2 of the research document:
  1. IDLE       - Pre-flight, waiting for arm command
  2. TAKEOFF    - Ascending to tactical altitude
  3. SEARCH     - Scanning for target (yaw rotation)
  4. TRACK      - Pursuing target using PN guidance + IBVS
  5. ENGAGE     - Terminal intercept maneuver

Transitions are deterministic and fully traceable (Sec 5.1).
"""

import numpy as np
from . import defaults as D
from enum import Enum, auto


class DroneState(Enum):
    """Enumeration of all FSM states."""
    IDLE = auto()
    TAKEOFF = auto()
    SEARCH = auto()
    TRACK = auto()
    ENGAGE = auto()
    RTL = auto()        # Return to Launch (safety)
    COMPLETE = auto()   # Mission complete


class FSMEvent:
    """Events that trigger state transitions."""
    ARM_COMMAND = "arm_command"
    ALTITUDE_REACHED = "altitude_reached"
    TARGET_DETECTED = "target_detected"
    TARGET_LOST = "target_lost"
    IN_KILL_RANGE = "in_kill_range"
    ENGAGE_COMPLETE = "engage_complete"
    BATTERY_LOW = "battery_low"
    GEOFENCE_BREACH = "geofence_breach"


class DogfightFSM:
    """
    Deterministic Finite State Machine for autonomous aerial engagement.
    
    Provides transparent decision-making framework where every behavior
    can be traced to a specific logic gate (Sec 5.1).
    """
    
    def __init__(self, config: dict = None):
        """
        Args:
            config: Optional configuration overrides
        """
        self.state = DroneState.IDLE
        self.prev_state = DroneState.IDLE
        
        # Default configuration
        cfg = config or {}
        self.tactical_altitude = cfg.get('tactical_altitude', D.TACTICAL_ALTITUDE)  # meters AGL
        self.altitude_tolerance = cfg.get('altitude_tolerance', 0.5)  # meters
        self.detection_threshold = cfg.get('detection_threshold', 0.7)
        self.search_yaw_rate = cfg.get('search_yaw_rate', D.SEARCH_YAW_RATE)
        self.target_lost_timeout = cfg.get('target_lost_timeout', D.TARGET_LOST_TIMEOUT)
        self.kill_radius = cfg.get('kill_radius', D.KILL_RADIUS)
        self.persistence_frames = cfg.get('persistence_frames', D.PERSISTENCE_FRAMES)
        self.geofence_radius = cfg.get('geofence_radius', D.GEOFENCE_RADIUS)
        self.max_altitude = cfg.get('max_altitude', D.MAX_ALTITUDE)
        self.min_battery = cfg.get('min_battery', 20.0)  # percent
        
        # Tracking timers
        self.time_in_state = 0.0
        self.target_lost_timer = 0.0
        self.detection_count = 0  # Persistence filter counter
        self.engage_timer = 0.0
        self.engage_duration = D.ENGAGE_DURATION  # Seconds to hold engage state
        
        # Telemetry log
        self.state_history = []
        self.transition_log = []
    
    def update(self, dt: float, sensor_data: dict) -> dict:
        """
        FSM update tick. Evaluates transitions and returns action commands.
        
        Args:
            dt: Time step in seconds
            sensor_data: Dictionary containing:
                'altitude': current altitude AGL (positive up)
                'position': [x, y, z] NED position
                'target_visible': bool
                'target_range': estimated range to target (m)
                'target_confidence': detection confidence [0, 1]
                'battery_percent': remaining battery
                'distance_from_home': distance from launch point
                
        Returns:
            action: dict with commands for the drone
        """
        self.time_in_state += dt
        prev = self.state
        
        # Safety checks (always active, Sec 8.2)
        if self._check_safety(sensor_data):
            return self._get_action(sensor_data)
        
        # State-specific logic
        if self.state == DroneState.IDLE:
            self._handle_idle(sensor_data)
            
        elif self.state == DroneState.TAKEOFF:
            self._handle_takeoff(sensor_data)
            
        elif self.state == DroneState.SEARCH:
            self._handle_search(dt, sensor_data)
            
        elif self.state == DroneState.TRACK:
            self._handle_track(dt, sensor_data)
            
        elif self.state == DroneState.ENGAGE:
            self._handle_engage(dt, sensor_data)
            
        elif self.state == DroneState.RTL:
            self._handle_rtl(sensor_data)
        
        # Log transition
        if self.state != prev:
            self.transition_log.append({
                'from': prev.name,
                'to': self.state.name,
                'time': self.time_in_state
            })
            self.prev_state = prev
            self.time_in_state = 0.0
        
        self.state_history.append(self.state)
        return self._get_action(sensor_data)
    
    def _transition(self, new_state: DroneState, reason: str = ""):
        """Execute a state transition."""
        self.state = new_state
    
    def _check_safety(self, data: dict) -> bool:
        """
        Check safety constraints (Sec 8.2: Geofencing, battery).
        Returns True if safety override triggered.
        """
        if self.state in (DroneState.IDLE, DroneState.RTL, DroneState.COMPLETE):
            return False
        
        # Geofence check
        dist = data.get('distance_from_home', 0)
        if dist > self.geofence_radius:
            self._transition(DroneState.RTL, "Geofence breach")
            return True
        
        # Altitude ceiling
        alt = data.get('altitude', 0)
        if alt > self.max_altitude:
            self._transition(DroneState.RTL, "Altitude ceiling breach")
            return True
        
        # Battery check
        battery = data.get('battery_percent', 100)
        if battery < self.min_battery:
            self._transition(DroneState.RTL, "Battery low")
            return True
        
        return False
    
    def _handle_idle(self, data: dict):
        """IDLE state: wait for arm command."""
        if data.get('arm_command', False):
            self._transition(DroneState.TAKEOFF, "Arm command received")
    
    def _handle_takeoff(self, data: dict):
        """TAKEOFF: ascend to tactical altitude."""
        alt = data.get('altitude', 0)
        if abs(alt - self.tactical_altitude) < self.altitude_tolerance:
            self._transition(DroneState.SEARCH, "Tactical altitude reached")
    
    def _handle_search(self, dt: float, data: dict):
        """SEARCH: scan for target with yaw rotation."""
        if data.get('target_visible', False):
            conf = data.get('target_confidence', 0)
            if conf >= self.detection_threshold:
                self.detection_count += 1
                # Persistence filter (Sec 8.2): require consecutive detections
                if self.detection_count >= self.persistence_frames:
                    self._transition(DroneState.TRACK, "Target acquired")
                    self.detection_count = 0
            else:
                self.detection_count = 0
        else:
            self.detection_count = 0
    
    def _handle_track(self, dt: float, data: dict):
        """TRACK: pursue target using guidance law."""
        # Check kill range FIRST — regardless of sensor detection
        rng = data.get('target_range', float('inf'))
        if rng < self.kill_radius:
            self._transition(DroneState.ENGAGE, "In kill range")
            self.engage_timer = 0.0
            return

        if data.get('target_visible', False):
            self.target_lost_timer = 0.0
        else:
            # Target lost - start timeout
            self.target_lost_timer += dt
            if self.target_lost_timer > self.target_lost_timeout:
                self._transition(DroneState.SEARCH, "Target lost timeout")
                self.target_lost_timer = 0.0
    
    def _handle_engage(self, dt: float, data: dict):
        """ENGAGE: terminal intercept — stay engaged while target is close."""
        self.engage_timer += dt
        
        if data.get('target_visible', False):
            rng = data.get('target_range', float('inf'))
            # Stay engaged while within 2x kill radius
            if rng > self.kill_radius * 2.0:
                # Target moved away — re-track
                self._transition(DroneState.TRACK, "Target outside engagement zone")
                self.engage_timer = 0.0
        else:
            # Target lost during engagement — search
            self.target_lost_timer += dt
            if self.target_lost_timer > self.target_lost_timeout:
                self._transition(DroneState.SEARCH, "Target lost during engage")
                self.target_lost_timer = 0.0
                self.engage_timer = 0.0
    
    def _handle_rtl(self, data: dict):
        """RTL: return to launch position."""
        dist = data.get('distance_from_home', 0)
        alt = data.get('altitude', 0)
        if dist < 3.0 and alt < 2.0:
            self._transition(DroneState.COMPLETE, "Landed at home")
    
    def _get_action(self, data: dict) -> dict:
        """
        Generate action commands based on current state.
        
        Returns:
            dict with command type and parameters
        """
        if self.state == DroneState.IDLE:
            return {'mode': 'idle', 'vx': 0, 'vy': 0, 'vz': 0, 'yaw_rate': 0}
            
        elif self.state == DroneState.TAKEOFF:
            alt = data.get('altitude', 0)
            alt_error = self.tactical_altitude - alt
            # NED: negative vz = climb. If alt < tactical, alt_error > 0, need vz < 0
            vz = np.clip(-alt_error * 0.8, -3.0, 3.0)
            return {'mode': 'takeoff', 'vx': 0, 'vy': 0, 'vz': vz, 'yaw_rate': 0}
            
        elif self.state == DroneState.SEARCH:
            return {
                'mode': 'search',
                'vx': 0, 'vy': 0, 'vz': 0,
                'yaw_rate': self.search_yaw_rate  # Constant yaw scan
            }
            
        elif self.state == DroneState.TRACK:
            return {'mode': 'track'}  # Guidance commands computed externally
            
        elif self.state == DroneState.ENGAGE:
            return {'mode': 'engage'}  # Max acceleration
            
        elif self.state == DroneState.RTL:
            return {'mode': 'rtl'}
            
        elif self.state == DroneState.COMPLETE:
            return {'mode': 'complete', 'vx': 0, 'vy': 0, 'vz': 0, 'yaw_rate': 0}
        
        return {'mode': 'idle', 'vx': 0, 'vy': 0, 'vz': 0, 'yaw_rate': 0}
    
    def force_start(self):
        """Force-start the mission (skip IDLE wait)."""
        self._transition(DroneState.TAKEOFF, "Force start")
