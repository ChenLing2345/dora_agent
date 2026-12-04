"""Hardware safety guard for the reBotArm backend.

Ported from reBotArm_develop_hjx's sim2real SafetyGuard, but **non-raising**: it
returns a result the dora node acts on (estop + freeze) instead of crashing the
process. Operates entirely in the REAL (motor) joint convention.

Three protections (all from the proven sim2real script):
  1. joint-limit clip      — never command outside the (real) joint range.
  2. per-cycle rate limit  — clamp command change to +/- max_step (velocity cap).
  3. tracking-error breach — if |target - feedback| exceeds max_tracking_error for
                             breach_samples consecutive cycles, flag a breach so
                             the node can e-stop (a stuck/uncommanded joint).
Plus 2pi unwrap so multi-turn feedback never yanks a joint a full revolution.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .mapping import clip_rate, unwrap_near


@dataclass
class GuardResult:
    command: np.ndarray      # rate-limited, unwrapped command to send (real coords)
    tracking_error: float    # max |target - feedback| this cycle (rad)
    breached: bool           # True -> node should estop + stop motion


class SafetyGuard:
    def __init__(self, real_lower: np.ndarray, real_upper: np.ndarray,
                 max_step: np.ndarray, max_tracking_error: float,
                 breach_samples: int = 20) -> None:
        self.real_lower = np.asarray(real_lower, dtype=np.float64)
        self.real_upper = np.asarray(real_upper, dtype=np.float64)
        self.max_step = np.asarray(max_step, dtype=np.float64)
        self.max_tracking_error = float(max_tracking_error)
        self.breach_samples = max(int(breach_samples), 1)
        self.command: np.ndarray | None = None
        self._breach_count = 0

    def initialize(self, q_real_now: np.ndarray) -> np.ndarray:
        """Seed the command at the current feedback so the first cycle doesn't jump."""
        self.command = np.asarray(q_real_now, dtype=np.float64).copy()
        self._breach_count = 0
        return self.command.copy()

    def step(self, q_target: np.ndarray, q_feedback: np.ndarray) -> GuardResult:
        if self.command is None:
            self.initialize(q_feedback)

        q_feedback = np.asarray(q_feedback, dtype=np.float64)
        q_target = np.clip(np.asarray(q_target, dtype=np.float64),
                           self.real_lower, self.real_upper)
        q_target = unwrap_near(q_target, q_feedback)
        previous = unwrap_near(self.command, q_feedback)

        tracking_error = float(np.max(np.abs(q_target - q_feedback)))
        breached = False
        if tracking_error > self.max_tracking_error:
            self._breach_count += 1
            if self._breach_count >= self.breach_samples:
                breached = True
        else:
            self._breach_count = 0

        self.command = clip_rate(q_target, previous, self.max_step)
        return GuardResult(command=self.command.copy(),
                           tracking_error=tracking_error, breached=breached)
