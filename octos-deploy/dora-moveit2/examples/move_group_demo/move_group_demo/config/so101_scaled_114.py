#!/usr/bin/env python3
"""
SO-101 scaled 1.14x hardware configuration.

Incremental variant of move_group_demo.config.so101 for the enlarged arm. It keeps
the original joint order, limits, named poses, and controller assumptions, while
scaling only geometry used by FK/IK and collision envelopes.
"""

import numpy as np

from move_group_demo.config import so101 as _so101


_SCALE = 1.14


class SO101Scaled114Config:
    """SO-101 5-DOF arm, uniformly scaled by 1.14 in physical geometry."""

    SCALE = _SCALE
    NUM_JOINTS = _so101.SO101Config.NUM_JOINTS
    ARM_QPOS_START = _so101.SO101Config.ARM_QPOS_START

    JOINT_CONFIGS = _so101.SO101Config.JOINT_CONFIGS
    JOINT_LOWER_LIMITS = _so101.SO101Config.JOINT_LOWER_LIMITS.copy()
    JOINT_UPPER_LIMITS = _so101.SO101Config.JOINT_UPPER_LIMITS.copy()
    JOINT_VELOCITY_LIMITS = _so101.SO101Config.JOINT_VELOCITY_LIMITS.copy()
    JOINT_EFFORT_LIMITS = _so101.SO101Config.JOINT_EFFORT_LIMITS.copy()

    LINK_TRANSFORMS = [
        {
            **tf,
            "xyz": (np.array(tf["xyz"], dtype=float) * _SCALE).tolist(),
            "rpy": list(tf["rpy"]),
            "axis": list(tf["axis"]),
        }
        for tf in _so101.SO101Config.LINK_TRANSFORMS
    ]

    EE_OFFSET = _so101.SO101Config.EE_OFFSET * _SCALE
    COLLISION_GEOMETRY = [
        (shape, (np.array(size, dtype=float) * _SCALE).tolist())
        for shape, size in _so101.SO101Config.COLLISION_GEOMETRY
    ]
    COLLISION_MARGIN = _so101.SO101Config.COLLISION_MARGIN * _SCALE
    MAX_ACCELERATION = _so101.SO101Config.MAX_ACCELERATION.copy()

    HOME_CONFIG = _so101.SO101Config.HOME_CONFIG.copy()
    SAFE_CONFIG = HOME_CONFIG.copy()
    NAMED_POSES = {
        name: pose.copy()
        for name, pose in _so101.SO101Config.NAMED_POSES.items()
    }

    @staticmethod
    def get_joint_limits():
        return SO101Scaled114Config.JOINT_LOWER_LIMITS, SO101Scaled114Config.JOINT_UPPER_LIMITS

    @staticmethod
    def get_velocity_limits():
        return SO101Scaled114Config.JOINT_VELOCITY_LIMITS

    @staticmethod
    def is_config_valid(q):
        return (
            np.all(q >= SO101Scaled114Config.JOINT_LOWER_LIMITS)
            and np.all(q <= SO101Scaled114Config.JOINT_UPPER_LIMITS)
        )

    @staticmethod
    def clip_to_limits(q):
        return np.clip(q, SO101Scaled114Config.JOINT_LOWER_LIMITS, SO101Scaled114Config.JOINT_UPPER_LIMITS)
