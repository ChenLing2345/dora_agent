"""RobotBackend interface + factory.

This is the `if sim_only: MujocoRobot() else: B601DMHardware()` abstraction, made
explicit. Both the existing MuJoCo sim node (`mujoco_sim`, in dora-moveit2) and the
hardware backend honor the SAME execution contract:

    set_arm_target(q_sim)      # 6 arm joint targets, sim/RobotConfig convention
    set_gripper_width(w)       # SPEC gripper width in meters (0=closed)
    read_state() -> (qpos, qvel)   # joint_positions in the SIM qpos layout
    estop(); close()

The dora node is generic over this interface; the dataflow chooses the backend via
ROBOT_BACKEND (b601dm | loopback). Sim uses the existing mujoco_sim node instead.
"""
from __future__ import annotations

import json
import os
from typing import Optional, Protocol, Tuple

import numpy as np


class RobotBackend(Protocol):
    def start(self) -> None: ...
    def set_arm_target(self, q_sim: np.ndarray) -> None: ...
    def set_gripper_width(self, width_m: float) -> None: ...
    def read_state(self) -> Tuple[np.ndarray, np.ndarray]: ...
    def estop(self) -> None: ...
    def close(self) -> None: ...
    @property
    def breached(self) -> bool: ...


def load_manifest(path: Optional[str] = None) -> dict:
    path = path or os.environ.get("ROBOT_MANIFEST")
    if not path:
        return {}
    with open(path) as f:
        return json.load(f)


def make_backend(name: Optional[str] = None, manifest: Optional[dict] = None,
                 arm=None) -> RobotBackend:
    """Construct a backend by name (env ROBOT_BACKEND if not given).

    `arm` lets tests inject a fake hardware handle into the b601dm backend.
    """
    name = (name or os.environ.get("ROBOT_BACKEND", "loopback")).lower()
    manifest = manifest if manifest is not None else load_manifest()
    if name in ("loopback", "fake", "echo"):
        from .loopback import LoopbackBackend
        return LoopbackBackend(manifest)
    if name in ("b601dm", "rebot-hw"):
        from .b601dm import B601DMBackend
        return B601DMBackend(manifest, arm=arm)
    if name in ("lerobot", "so101", "so100", "koch", "omx", "openarm"):
        # One backend for the whole LeRobot arm family (so101/koch/omx/openarm/rebot_b601).
        from .lerobot_backend import LeRobotBackend
        return LeRobotBackend(manifest, robot=arm)
    raise ValueError(f"Unknown ROBOT_BACKEND: {name!r} (use 'lerobot', 'b601dm', or 'loopback')")
