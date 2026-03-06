"""
Fuzzy Logic Controller for Defender Drone Path Planning.

Implements a Mamdani-type fuzzy inference system with triangular
membership functions and centroid defuzzification.

Inputs:
  - range_to_target: distance to adversary (m)
  - closing_rate: rate of range decrease (m/s, positive = closing)
  - bearing_error: angular offset to target (rad, positive = target is right)

Outputs:
  - pursuit_speed: commanded speed (m/s)
  - turn_rate: commanded yaw rate (rad/s)

This module is self-contained (no external fuzzy library needed)
and integrates with the existing guidance pipeline.
"""

import numpy as np
from . import defaults as D


# ──────────────────────────────────────────────────
#  Membership Functions
# ──────────────────────────────────────────────────

def trimf(x: float, a: float, b: float, c: float) -> float:
    """Triangular membership function.  a <= b <= c."""
    if x <= a or x >= c:
        return 0.0
    elif x <= b:
        return (x - a) / (b - a) if b != a else 1.0
    else:
        return (c - x) / (c - b) if c != b else 1.0


def trapmf(x: float, a: float, b: float, c: float, d: float) -> float:
    """Trapezoidal membership function.  a <= b <= c <= d."""
    if x <= a or x >= d:
        return 0.0
    elif x <= b:
        return (x - a) / (b - a) if b != a else 1.0
    elif x <= c:
        return 1.0
    else:
        return (d - x) / (d - c) if d != c else 1.0


# ──────────────────────────────────────────────────
#  Fuzzy Sets
# ──────────────────────────────────────────────────

class FuzzyVariable:
    """A linguistic variable with named membership functions."""

    def __init__(self, name: str, universe_min: float, universe_max: float,
                 resolution: int = 200):
        self.name = name
        self.lo = universe_min
        self.hi = universe_max
        self.resolution = resolution
        self.terms: dict[str, callable] = {}

    def add_term(self, label: str, mf_func):
        """Register a named fuzzy set (e.g. 'close', 'far')."""
        self.terms[label] = mf_func

    def fuzzify(self, crisp_value: float) -> dict[str, float]:
        """Evaluate all membership functions for a crisp input."""
        return {label: mf(crisp_value) for label, mf in self.terms.items()}

    @property
    def universe(self):
        return np.linspace(self.lo, self.hi, self.resolution)


# ──────────────────────────────────────────────────
#  Fuzzy Controller
# ──────────────────────────────────────────────────

class FuzzyDefenderController:
    """
    Fuzzy logic guidance controller for the defender (Blue) drone.

    Replaces / augments PN guidance with a human-interpretable rule base.
    """

    def __init__(self, max_speed: float = D.FUZZY_MAX_SPEED, max_yaw_rate: float = D.FUZZY_MAX_YAW_RATE):
        self.max_speed = max_speed
        self.max_yaw_rate = max_yaw_rate   # ~90 deg/s

        # --- INPUT variables ---
        self.range_var = FuzzyVariable('range', 0, 200)
        self.range_var.add_term('close',  lambda x: trapmf(x, 0, 0, 5, 20))
        self.range_var.add_term('medium', lambda x: trimf(x, 10, 40, 80))
        self.range_var.add_term('far',    lambda x: trapmf(x, 60, 100, 200, 200))

        self.closing_var = FuzzyVariable('closing_rate', -15, 20)
        self.closing_var.add_term('diverging', lambda x: trapmf(x, -15, -15, -5, 0))
        self.closing_var.add_term('steady',    lambda x: trimf(x, -3, 0, 3))
        self.closing_var.add_term('closing',   lambda x: trapmf(x, 0, 5, 20, 20))

        self.bearing_var = FuzzyVariable('bearing_error', -np.pi, np.pi)
        self.bearing_var.add_term('hard_left',  lambda x: trapmf(x, -np.pi, -np.pi, -1.0, -0.3))
        self.bearing_var.add_term('left',       lambda x: trimf(x, -0.6, -0.25, 0.0))
        self.bearing_var.add_term('center',     lambda x: trimf(x, -0.15, 0.0, 0.15))
        self.bearing_var.add_term('right',      lambda x: trimf(x, 0.0, 0.25, 0.6))
        self.bearing_var.add_term('hard_right', lambda x: trapmf(x, 0.3, 1.0, np.pi, np.pi))

        # --- OUTPUT variables ---
        self.speed_var = FuzzyVariable('pursuit_speed', 0, max_speed)
        self.speed_var.add_term('slow',   lambda x: trapmf(x, 0, 0, 3, 6))
        self.speed_var.add_term('medium', lambda x: trimf(x, 4, 8, 12))
        self.speed_var.add_term('fast',   lambda x: trapmf(x, 10, 13, max_speed, max_speed))

        self.turn_var = FuzzyVariable('turn_rate', -max_yaw_rate, max_yaw_rate)
        self.turn_var.add_term('hard_left',  lambda x: trapmf(x, -max_yaw_rate, -max_yaw_rate, -1.0, -0.3))
        self.turn_var.add_term('soft_left',  lambda x: trimf(x, -0.6, -0.25, 0.0))
        self.turn_var.add_term('straight',   lambda x: trimf(x, -0.15, 0.0, 0.15))
        self.turn_var.add_term('soft_right', lambda x: trimf(x, 0.0, 0.25, 0.6))
        self.turn_var.add_term('hard_right', lambda x: trapmf(x, 0.3, 1.0, max_yaw_rate, max_yaw_rate))

        # --- RULE BASE ---
        # Each rule: (range, closing, bearing) → (speed, turn)
        # None means "don't care" for that input
        self.rules = [
            # ── Far range: close the gap aggressively ──
            ('far', 'diverging', None,        'fast',   None),
            ('far', 'steady',    None,        'fast',   None),
            ('far', 'closing',   None,        'fast',   None),
            ('far', None,        'hard_left', None,     'hard_left'),
            ('far', None,        'left',      None,     'soft_left'),
            ('far', None,        'center',    None,     'straight'),
            ('far', None,        'right',     None,     'soft_right'),
            ('far', None,        'hard_right',None,     'hard_right'),

            # ── Medium range: balanced pursuit ──
            ('medium', 'diverging', None,       'fast',   None),
            ('medium', 'steady',    None,       'medium', None),
            ('medium', 'closing',   None,       'medium', None),
            ('medium', None,        'hard_left','medium', 'hard_left'),
            ('medium', None,        'left',     'medium', 'soft_left'),
            ('medium', None,        'center',   'medium', 'straight'),
            ('medium', None,        'right',    'medium', 'soft_right'),
            ('medium', None,        'hard_right','medium','hard_right'),

            # ── Close range: slow down, fine corrections ──
            ('close', 'diverging', None,       'medium', None),
            ('close', 'steady',    None,       'slow',   None),
            ('close', 'closing',   None,       'slow',   None),
            ('close', None,        'hard_left','slow',   'hard_left'),
            ('close', None,        'left',     'slow',   'soft_left'),
            ('close', None,        'center',   'slow',   'straight'),
            ('close', None,        'right',    'slow',   'soft_right'),
            ('close', None,        'hard_right','slow',  'hard_right'),
        ]

    # ────────────── Inference ──────────────

    def compute(self, range_to_target: float, closing_rate: float,
                bearing_error: float) -> dict:
        """
        Run fuzzy inference.

        Args:
            range_to_target: distance in metres
            closing_rate: positive means closing (m/s)
            bearing_error: signed angle, positive = target is to the right (rad)

        Returns:
            dict with 'speed' (m/s) and 'turn_rate' (rad/s)
        """
        # 1. Fuzzify inputs
        r_mf = self.range_var.fuzzify(range_to_target)
        c_mf = self.closing_var.fuzzify(closing_rate)
        b_mf = self.bearing_var.fuzzify(bearing_error)

        # 2. Evaluate rules → aggregate output membership
        speed_agg = np.zeros(self.speed_var.resolution)
        turn_agg  = np.zeros(self.turn_var.resolution)
        speed_u   = self.speed_var.universe
        turn_u    = self.turn_var.universe

        for (r_term, c_term, b_term, s_term, t_term) in self.rules:
            # Firing strength = AND (min) of all non-None antecedents
            strengths = []
            if r_term is not None:
                strengths.append(r_mf.get(r_term, 0.0))
            if c_term is not None:
                strengths.append(c_mf.get(c_term, 0.0))
            if b_term is not None:
                strengths.append(b_mf.get(b_term, 0.0))

            if not strengths:
                continue
            alpha = min(strengths)
            if alpha < 1e-9:
                continue

            # Clip consequent membership at firing strength (Mamdani)
            if s_term is not None:
                s_mf_func = self.speed_var.terms[s_term]
                for i, val in enumerate(speed_u):
                    speed_agg[i] = max(speed_agg[i], min(alpha, s_mf_func(val)))

            if t_term is not None:
                t_mf_func = self.turn_var.terms[t_term]
                for i, val in enumerate(turn_u):
                    turn_agg[i] = max(turn_agg[i], min(alpha, t_mf_func(val)))

        # 3. Defuzzify (centroid)
        speed = self._centroid(speed_u, speed_agg, fallback=self.max_speed * 0.5)
        turn  = self._centroid(turn_u, turn_agg, fallback=0.0)

        return {'speed': float(speed), 'turn_rate': float(turn)}

    @staticmethod
    def _centroid(universe: np.ndarray, aggregated: np.ndarray,
                  fallback: float = 0.0) -> float:
        """Centroid defuzzification."""
        total = np.sum(aggregated)
        if total < 1e-9:
            return fallback
        return float(np.sum(universe * aggregated) / total)
