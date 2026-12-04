"""B601DMBackend — drives the real reBotArm B601-DM over reBotArm_control_py.

Wraps a `RobotArm` (6 Damiao joints + an optional 7th gripper motor on the same
/dev/ttyACM0 bus) in POS_VEL position mode, applies the sim<->real calibration and
the SafetyGuard, and exposes the RobotBackend contract. The motor SDK
(reBotArm_control_py / motorbridge) is imported lazily in start(), so this module
imports — and unit-tests — without hardware. A fake `arm` handle can be injected.

Per-tick loop (matches rebot_mujoco_sim2real_position_setting.py):
    feedback = arm.get_positions()
    cmd = SafetyGuard.step(sim_to_real(target), feedback)   # limits + rate + tracking
    arm.pos_vel([cmd(6), gripper_angle], vlim)
A tracking breach disables the arm (e-stop) and latches `breached`.
"""
from __future__ import annotations

from typing import Optional, Tuple

import numpy as np

from .mapping import (build_state_vector, gripper_angle_to_width,
                      gripper_width_to_angle, real_joint_limits, sim_to_real,
                      real_to_sim)
from .safety import SafetyGuard

# reBot joint ranges (sim/RobotConfig convention), from rebot_pickplace.xml.
_DEFAULT_SIM_LOWER = [-2.8, -3.14, -3.14, -1.87, -1.57, -3.14]
_DEFAULT_SIM_UPPER = [2.8, 0.0, 0.0, 1.57, 1.57, 3.14]


class B601DMBackend:
    def __init__(self, manifest: dict, arm=None, cfg_path: Optional[str] = None) -> None:
        m = manifest or {}
        self._cfg_path = cfg_path or m.get("arm_cfg_path")  # 7-motor yaml: 6 arm + gripper
        self._arm = arm  # injectable; real RobotArm built in start() if None

        self._signs = np.asarray(m.get("signs", [1, 1, 1, 1, 1, 1]), dtype=np.float64)
        self._offsets = np.asarray(m.get("offsets", [0, 0, 0, 0, 0, 0]), dtype=np.float64)
        self._vlim = np.asarray(m.get("vlim", [1.5, 1.5, 1.5, 3.0, 3.0, 3.0]), dtype=np.float64)
        self._max_step = np.asarray(m.get("max_step", [0.05, 0.05, 0.05, 0.06, 0.06, 0.06]), dtype=np.float64)
        self._sim_lower = np.asarray(m.get("sim_lower", _DEFAULT_SIM_LOWER), dtype=np.float64)
        self._sim_upper = np.asarray(m.get("sim_upper", _DEFAULT_SIM_UPPER), dtype=np.float64)
        self._soft_margin = float(m.get("soft_margin", 0.02))
        self._max_tracking_error = float(m.get("max_tracking_error", 0.8))
        self._breach_samples = int(m.get("tracking_breach_samples", 20))
        self._gripper_vlim = float(m.get("gripper_vlim", 3.0))

        # gripper width(m) <-> motor angle(rad) calibration
        self._grip_open_w = float(m.get("grip_open_w", 0.085))
        self._grip_open_angle = float(m.get("grip_open_angle", 0.0))
        self._grip_closed_angle = float(m.get("grip_closed_angle", 1.2))
        self._arm_qpos_start = int(m.get("arm_qpos_start", 7))

        self._target_sim = np.asarray(m.get("arm_home", [0, 0, 0, 0, 0, 0]), dtype=np.float64)
        self._gripper_w = self._grip_open_w
        self._guard: Optional[SafetyGuard] = None
        self._has_gripper = False
        self._breached = False
        self._last_pos = self._target_sim.copy()
        self._last_vel = np.zeros(6)

    # ----- lifecycle -----
    def start(self) -> None:
        if self._arm is None:
            from reBotArm_control_py.actuator import RobotArm  # lazy hardware import
            self._arm = RobotArm(cfg_path=self._cfg_path)
        self._has_gripper = getattr(self._arm, "num_joints", 6) >= 7

        self._arm.connect()
        self._arm.enable()
        full_vlim = self._vlim if not self._has_gripper else np.append(self._vlim, self._gripper_vlim)
        self._arm.mode_pos_vel(vlim=full_vlim)

        real_lower, real_upper = real_joint_limits(
            self._sim_lower, self._sim_upper, self._signs, self._offsets, self._soft_margin)
        self._guard = SafetyGuard(real_lower, real_upper, self._max_step,
                                  self._max_tracking_error, self._breach_samples)
        fb = self._arm.get_positions(request=True)[:6]
        self._guard.initialize(fb)
        self._target_sim = real_to_sim(fb, self._signs, self._offsets)  # start where we are

    # ----- commands -----
    def set_arm_target(self, q_sim: np.ndarray) -> None:
        self._target_sim = np.asarray(q_sim, dtype=np.float64).reshape(-1)[:6]

    def set_gripper_width(self, width_m: float) -> None:
        self._gripper_w = float(width_m)

    def _gripper_angle(self) -> float:
        return gripper_width_to_angle(self._gripper_w, self._grip_open_w,
                                      self._grip_open_angle, self._grip_closed_angle)

    def step(self) -> None:
        """One control cycle: read feedback, guard, send POS_VEL. Call per dora tick."""
        if self._arm is None or self._guard is None or self._breached:
            return
        fb = np.asarray(self._arm.get_positions(request=True), dtype=np.float64)
        self._last_pos, self._last_vel = fb, np.asarray(
            self._arm.get_velocities(request=False), dtype=np.float64)
        target_real = sim_to_real(self._target_sim, self._signs, self._offsets)
        res = self._guard.step(target_real, fb[:6])
        if res.breached:
            self._breached = True
            self.estop()
            print(f"[b601dm] SAFETY BREACH: tracking_error={res.tracking_error:.3f} rad -> e-stop", flush=True)
            return
        cmd = res.command
        if self._has_gripper:
            cmd = np.append(cmd, self._gripper_angle())
        self._arm.pos_vel(cmd, vlim=(self._vlim if not self._has_gripper
                                     else np.append(self._vlim, self._gripper_vlim)))

    def read_state(self) -> Tuple[np.ndarray, np.ndarray]:
        arm_real = self._last_pos[:6]
        arm_sim = real_to_sim(arm_real, self._signs, self._offsets)
        grip_w = self._gripper_w
        if self._has_gripper and len(self._last_pos) >= 7:
            grip_w = gripper_angle_to_width(self._last_pos[6], self._grip_open_w,
                                            self._grip_open_angle, self._grip_closed_angle)
        qpos = build_state_vector(arm_sim, grip_w, self._arm_qpos_start)
        qvel = np.zeros_like(qpos)
        qvel[self._arm_qpos_start:self._arm_qpos_start + 6] = self._last_vel[:6]
        return qpos, qvel

    def estop(self) -> None:
        if self._arm is not None:
            try:
                self._arm.estop()
            except Exception as e:  # noqa: BLE001
                print(f"[b601dm] estop error: {e}", flush=True)

    def close(self) -> None:
        if self._arm is not None:
            try:
                self._arm.disconnect()
            except Exception:
                pass

    @property
    def breached(self) -> bool:
        return self._breached
