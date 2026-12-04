"""LoopbackBackend — a dependency-free dev/CI backend.

Echoes commanded arm targets straight back as feedback (perfect tracking, no
dynamics), so the dora node + dataflow can be exercised end-to-end without MuJoCo
or real motors. NOT a physics sim — for that, use the real `mujoco_sim` node.
"""
from __future__ import annotations

from typing import Tuple

import numpy as np

from .mapping import build_state_vector


class LoopbackBackend:
    def __init__(self, manifest: dict) -> None:
        home = manifest.get("arm_home")
        self._n = int(manifest.get("num_joints", len(home) if home else 6))
        self._arm = (np.asarray(home, dtype=np.float64) if home
                     else np.zeros(self._n, dtype=np.float64))[: self._n]
        self._gripper_w = float(manifest.get("grip_open_w", 0.085))
        self._arm_qpos_start = int(manifest.get("arm_qpos_start", 7))
        self._gripper_slots = int(manifest.get("gripper_slots", 2))

    def start(self) -> None:
        pass

    def set_arm_target(self, q_sim: np.ndarray) -> None:
        self._arm = np.asarray(q_sim, dtype=np.float64).reshape(-1)[: self._n]

    def set_gripper_width(self, width_m: float) -> None:
        self._gripper_w = float(width_m)

    def read_state(self) -> Tuple[np.ndarray, np.ndarray]:
        qpos = build_state_vector(self._arm, self._gripper_w, self._arm_qpos_start,
                                  gripper_slots=self._gripper_slots)
        return qpos, np.zeros_like(qpos)

    def estop(self) -> None:
        pass

    def close(self) -> None:
        pass

    @property
    def breached(self) -> bool:
        return False
