"""Pure sim<->real mapping helpers for the reBotArm hardware backend.

All functions are pure (numpy only) so they unit-test without hardware. Ported
from reBotArm_develop_hjx/mujoco/rebot_mujoco_sim2real_position_setting.py, which
is the proven sim->hardware bridge.

Conventions
-----------
- "sim" joint angles are in the MuJoCo / RobotConfig convention (what the dora
  planner + trajectory_executor emit).
- "real" joint angles are in the motor convention reported/consumed by RobotArm.
- Per-joint calibration: q_real = (q_sim - offsets) / signs   (and the inverse).
"""
from __future__ import annotations

import numpy as np

TWO_PI = 2.0 * np.pi


def unwrap_near(values: np.ndarray, reference: np.ndarray) -> np.ndarray:
    """Shift each angle by multiples of 2pi to the branch nearest `reference`.

    Damiao feedback can flip between single-/multi-turn branches; commanding
    POS_VEL with a far-branch angle would yank the joint a full turn. This keeps
    targets on the same branch as the live feedback.
    """
    values = np.asarray(values, dtype=np.float64)
    reference = np.asarray(reference, dtype=np.float64)
    return values + TWO_PI * np.round((reference - values) / TWO_PI)


def clip_rate(target: np.ndarray, previous: np.ndarray, max_step: np.ndarray) -> np.ndarray:
    """Limit per-cycle command change to +/- max_step (velocity clamp)."""
    target = np.asarray(target, dtype=np.float64)
    previous = np.asarray(previous, dtype=np.float64)
    return previous + np.clip(target - previous, -max_step, max_step)


def sim_to_real(q_sim: np.ndarray, signs: np.ndarray, offsets: np.ndarray) -> np.ndarray:
    return (np.asarray(q_sim, dtype=np.float64) - offsets) / signs


def real_to_sim(q_real: np.ndarray, signs: np.ndarray, offsets: np.ndarray) -> np.ndarray:
    return np.asarray(q_real, dtype=np.float64) * signs + offsets


def real_joint_limits(sim_lower: np.ndarray, sim_upper: np.ndarray,
                      signs: np.ndarray, offsets: np.ndarray,
                      soft_margin: float = 0.0) -> tuple[np.ndarray, np.ndarray]:
    """Map sim joint ranges into the real (motor) convention, shrunk by margin.

    A negative sign flips lower/upper, so take element-wise min/max.
    """
    lo = (np.asarray(sim_lower, dtype=np.float64) - offsets) / signs
    hi = (np.asarray(sim_upper, dtype=np.float64) - offsets) / signs
    real_lower = np.minimum(lo, hi) + soft_margin
    real_upper = np.maximum(lo, hi) - soft_margin
    return real_lower, real_upper


# ---------------------------------------------------------------- gripper
def gripper_width_to_angle(width_m: float, open_w: float,
                           open_angle: float, closed_angle: float) -> float:
    """Map a SPEC gripper width (meters) to the reBot gripper MOTOR ANGLE (rad).

    The SPEC contract is width: 0 = closed, open_w = fully open. The reBot gripper
    is a Damiao position motor, so we interpolate to its calibrated open/closed
    angles. Clamped to the open..closed angle span.
    """
    frac = 0.0 if open_w == 0 else max(0.0, min(1.0, width_m / open_w))
    angle = closed_angle + frac * (open_angle - closed_angle)
    lo, hi = sorted((open_angle, closed_angle))
    return float(np.clip(angle, lo, hi))


def gripper_angle_to_width(angle: float, open_w: float,
                           open_angle: float, closed_angle: float) -> float:
    if open_angle == closed_angle:
        return 0.0
    frac = (angle - closed_angle) / (open_angle - closed_angle)
    return float(max(0.0, min(1.0, frac)) * open_w)


def gripper_width_to_percent(width_m: float, open_w: float,
                             open_pct: float = 100.0, closed_pct: float = 0.0) -> float:
    """Map SPEC width (meters) to a 0..100% gripper command (LeRobot RANGE_0_100)."""
    frac = 0.0 if open_w == 0 else max(0.0, min(1.0, width_m / open_w))
    return float(closed_pct + frac * (open_pct - closed_pct))


def gripper_percent_to_width(pct: float, open_w: float,
                             open_pct: float = 100.0, closed_pct: float = 0.0) -> float:
    if open_pct == closed_pct:
        return 0.0
    frac = (pct - closed_pct) / (open_pct - closed_pct)
    return float(max(0.0, min(1.0, frac)) * open_w)


# ---------------------------------------------------------------- state layout
def build_state_vector(arm_q_sim: np.ndarray, gripper_q: float,
                       arm_qpos_start: int, gripper_slots: int = 2,
                       width_to_slot: bool = True) -> np.ndarray:
    """Assemble a joint_positions vector matching the SIM qpos layout.

    The MuJoCo sim emits qpos as [object freejoint (arm_qpos_start floats)][arm 6]
    [gripper slots]. Real hardware has no object, so we PAD the leading slots with
    zeros. This keeps RobotConfig.ARM_QPOS_START unchanged (=7) so the downstream
    planner / trajectory_executor / move_group read the arm at the same indices on
    sim and hardware — nothing else in the dataflow changes.
    """
    arm_q_sim = np.asarray(arm_q_sim, dtype=np.float64).reshape(-1)
    vec = np.zeros(arm_qpos_start + arm_q_sim.size + gripper_slots, dtype=np.float64)
    vec[arm_qpos_start:arm_qpos_start + arm_q_sim.size] = arm_q_sim
    if gripper_slots > 0:
        vec[arm_qpos_start + arm_q_sim.size:] = gripper_q
    return vec
