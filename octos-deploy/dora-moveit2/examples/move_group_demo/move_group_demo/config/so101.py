#!/usr/bin/env python3
"""
SO-101 (LeRobot / TheRobotStudio SO-ARM101) Robot Configuration.

A low-cost **5-DOF arm + gripper** driven by Feetech STS3215 servos. This is the
config-tier proof that the octos/dora-moveit architecture handles a non-6-DOF arm:
NUM_JOINTS = 5. The dora-moveit MoveGroup framework is NUM_JOINTS-driven, and the
octos skill IK is now DOF-generic (a 5-DOF arm uses down-only grasp IK, since it
cannot hold a full 6-DOF orientation).

MODEL: use the official MuJoCo scene from TheRobotStudio/SO-ARM100 (Simulation/SO101,
so101_new_calib.xml), adapted object-first for the pick-and-place demo (the free
object owns qpos[0:7] so the arm sits at qpos[7:12]) — same convention as ur5e/rebot.

LINK_TRANSFORMS and EE_OFFSET mirror the SO101 MJCF chain to the hardware-calibrated
`pinch` site in models/so101_pickplace_hw_calibrated.xml. The pure simulation scene
models/so101_pickplace.xml keeps its original MuJoCo pick-place pinch point.
"""

import numpy as np
from dataclasses import dataclass
from typing import List, Tuple


@dataclass
class JointConfig:
    name: str
    lower_limit: float
    upper_limit: float
    velocity_limit: float
    effort_limit: float


class SO101Config:
    """SO-101 5-DOF arm configuration (sim convention)."""

    NUM_JOINTS = 5

    # object freejoint = qpos[0:7], arm = qpos[7:12], gripper = qpos[12:]
    ARM_QPOS_START = 7

    # 5 arm joints (STS3215). Ranges from SO-ARM100/Simulation/SO101/so101_new_calib.xml.
    JOINT_CONFIGS = [
        JointConfig("shoulder_pan",  -1.91986, 1.91986, 3.0, 3.35),
        JointConfig("shoulder_lift", -1.74533, 1.74533, 3.0, 3.35),
        JointConfig("elbow_flex",    -1.69, 1.69, 3.0, 3.35),
        JointConfig("wrist_flex",    -1.65806, 1.65806, 3.0, 3.35),
        JointConfig("wrist_roll",    -2.74385, 2.84121, 3.0, 3.35),
    ]

    JOINT_LOWER_LIMITS = np.array([j.lower_limit for j in JOINT_CONFIGS])
    JOINT_UPPER_LIMITS = np.array([j.upper_limit for j in JOINT_CONFIGS])
    JOINT_VELOCITY_LIMITS = np.array([j.velocity_limit for j in JOINT_CONFIGS])
    JOINT_EFFORT_LIMITS = np.array([j.effort_limit for j in JOINT_CONFIGS])

    # Joint body transforms from the SO101 MJCF chain, converted from MJCF
    # quaternions (w, x, y, z) to the FK RPY convention Rz(yaw) @ Ry(pitch) @ Rx(roll).
    LINK_TRANSFORMS = [
        {"xyz": [0.0388353, -8.97657e-09, 0.0624], "rpy": [np.pi, 0.0, np.pi], "axis": [0, 0, 1]},
        {"xyz": [-0.0303992, -0.0182778, -0.0542], "rpy": [0.0, -np.pi / 2, -np.pi / 2], "axis": [0, 0, 1]},
        {"xyz": [-0.11257, -0.028, 0.0], "rpy": [0.0, 0.0, np.pi / 2], "axis": [0, 0, 1]},
        {"xyz": [-0.1349, 0.0052, 0.0], "rpy": [0.0, 0.0, -np.pi / 2], "axis": [0, 0, 1]},
        {"xyz": [0.0, -0.0611, 0.0181], "rpy": [np.pi / 2, 0.04867951485346193, np.pi], "axis": [0, 0, 1]},
    ]

    # Hardware-calibrated physical pinch point. Do not use this value to define the
    # pure MuJoCo simulation grasp point in models/so101_pickplace.xml.
    EE_OFFSET = np.array([-0.0055, -0.0002, -0.0894])

    COLLISION_GEOMETRY = [
        ("sphere", [0.05]), ("sphere", [0.045]), ("sphere", [0.04]),
        ("sphere", [0.035]), ("sphere", [0.03]),
    ]

    COLLISION_MARGIN = 0.01
    MAX_ACCELERATION = np.array([5.0, 5.0, 5.0, 8.0, 8.0])

    HOME_CONFIG = np.array([
        -0.13117894657989382,
        -1.2926955637821202,
        0.7853981633974483,
        1.5707963267948966,
        -0.0805469449795383,
    ])
    SAFE_CONFIG = HOME_CONFIG.copy()

    NAMED_POSES = {
        "home": HOME_CONFIG,
        "safe": SAFE_CONFIG,
        "zero": np.zeros(5),
        "up": np.array([0.0, -1.4, 1.4, 0.0, 0.0]),
    }

    @staticmethod
    def get_joint_limits() -> Tuple[np.ndarray, np.ndarray]:
        return SO101Config.JOINT_LOWER_LIMITS, SO101Config.JOINT_UPPER_LIMITS

    @staticmethod
    def get_velocity_limits() -> np.ndarray:
        return SO101Config.JOINT_VELOCITY_LIMITS

    @staticmethod
    def is_config_valid(q: np.ndarray) -> bool:
        return (np.all(q >= SO101Config.JOINT_LOWER_LIMITS) and
                np.all(q <= SO101Config.JOINT_UPPER_LIMITS))

    @staticmethod
    def clip_to_limits(q: np.ndarray) -> np.ndarray:
        return np.clip(q, SO101Config.JOINT_LOWER_LIMITS, SO101Config.JOINT_UPPER_LIMITS)
