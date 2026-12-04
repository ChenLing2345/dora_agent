"""Tests for TrajectoryExecutor idle/hold behavior (no dora runtime needed)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import numpy as np

import trajectory_executor as te


class FakeConfig:
    HOME_CONFIG = [0.0] * 5
    SAFE_CONFIG = [0.0] * 5


te.load_config = lambda: FakeConfig()


def _idle_executor():
    ex = te.TrajectoryExecutor(num_joints=5, arm_qpos_start=0)
    ex.current_joints = np.array([0.1, 0.2, 0.3, 0.4, 0.5])  # 实测反馈
    ex.last_command = np.array([0.0, -1.4, 0.8, 1.57, 0.0])  # 最后命令
    ex.is_executing = False
    return ex


def test_silent_idle_hold_returns_none():
    # 真机模式：空闲不推流，由 rebot_hw 自身保持循环刚性锁定。
    # 若空闲继续推旧 last_command，断电恢复后会把臂拉回断电前位姿
    ex = _idle_executor()
    ex.idle_hold = "silent"
    assert ex.step() is None


def test_default_idle_hold_prefers_last_command():
    # 默认（仿真）模式：空闲刚性推最后命令，行为与改动前一致
    ex = _idle_executor()
    out = ex.step()
    assert out is not None
    assert np.allclose(out, ex.last_command)


def test_default_idle_hold_boot_fallback_uses_last_command_when_no_feedback():
    # 没有任何反馈时（启动瞬间）退回 last_command，不返回 HOME
    ex = te.TrajectoryExecutor(num_joints=5, arm_qpos_start=0)
    ex.current_joints = None
    ex.last_command = np.array([1.0, 2.0, 3.0, 4.0, 5.0])
    ex.is_executing = False
    out = ex.step()
    assert np.allclose(out, ex.last_command)


def test_default_idle_hold_returns_home_when_nothing_known():
    ex = te.TrajectoryExecutor(num_joints=5, arm_qpos_start=0)
    ex.current_joints = None
    ex.last_command = None
    ex.is_executing = False
    out = ex.step()
    assert np.allclose(out, FakeConfig.HOME_CONFIG)
