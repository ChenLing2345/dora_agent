"""LeRobotBackend — one backend for the whole LeRobot arm family.

LeRobot already abstracts each robot's motor SDK behind a unified Robot API
(connect / get_observation / send_action / disconnect, dict-keyed by `<motor>.pos`).
So a SINGLE backend covers SO-100/101, koch, omx, openarm — and even reBot
(lerobot ships `rebot_b601_follower`). Adding such an arm is then a *manifest*, not
new backend code: name the lerobot robot class + port + motor order + calibration.

Differences from B601DMBackend (all contained here):
  - actions/observations are DICTS keyed `"<motor>.pos"`, not arrays.
  - units are DEGREES (arm) and 0..100 PERCENT (gripper), not radians/motor-angles.
  - "e-stop" = disable torque on the bus (no hard estop in the SDK).
LeRobot also does its own goal-clipping (`max_relative_target`) and servo-tick
calibration, so the SafetyGuard here is an optional extra outer layer.

The motor SDK (`lerobot`) is imported lazily in start(); a fake robot can be
injected for hardware-free tests.
"""
from __future__ import annotations

from pathlib import Path
import time
from typing import List, Optional, Tuple

import numpy as np

from .mapping import (build_state_vector, gripper_percent_to_width,
                      gripper_width_to_percent, real_to_sim, sim_to_real)


class LeRobotBackend:
    def __init__(self, manifest: dict, robot=None) -> None:
        m = manifest or {}
        self._robot = robot  # injectable lerobot Robot; built in start() if None
        self._lerobot_class = m.get("lerobot_class", "lerobot.robots.so_follower.SO101Follower")
        self._port = m.get("port", "/dev/ttyACM1")
        self._robot_id = m.get("robot_id", "so101")
        self._calibration_dir = m.get("calibration_dir")

        # arm motor order (SO101: 5 arm joints), gripper handled separately
        self._motor_names: List[str] = list(m.get(
            "motor_names",
            ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]))
        self._gripper_name = m.get("gripper_name", "gripper")
        self._n = int(m.get("num_joints", len(self._motor_names)))

        # sim(radians) -> lerobot(degrees) calibration: deg = (rad*signs + offsets)*180/pi-ish.
        # We treat signs/offsets in the SIM (radian) convention, then convert rad->deg.
        self._signs = np.asarray(m.get("signs", [1.0] * self._n), dtype=np.float64)
        self._offsets = np.asarray(m.get("offsets", [0.0] * self._n), dtype=np.float64)
        self._use_degrees = bool(m.get("use_degrees", True))

        self._grip_open_w = float(m.get("grip_open_w", 0.085))
        self._grip_open_pct = float(m.get("grip_open_pct", 100.0))
        self._grip_closed_pct = float(m.get("grip_closed_pct", 0.0))
        self._arm_qpos_start = int(m.get("arm_qpos_start", 7))
        self._gripper_slots = int(m.get("gripper_slots", 2))

        self._target_sim = np.asarray(m.get("arm_home", [0.0] * self._n), dtype=np.float64)[: self._n]
        self._gripper_w = self._grip_open_w
        self._last_arm_sim = self._target_sim.copy()
        self._breached = False
        self._read_state_retries = max(1, int(m.get("read_state_retries", 3)))
        self._read_state_retry_delay_s = max(0.0, float(m.get("read_state_retry_delay_s", 0.03)))
        self._max_cached_state_reads = max(1, int(m.get("max_cached_state_reads", 25)))
        self._resync_after_failures = max(0, int(m.get("resync_after_failures", 3)))
        self._consecutive_read_failures = 0

    # ----- unit conversion -----
    def _sim_to_cmd(self, q_sim: np.ndarray) -> np.ndarray:
        """sim radians -> per-motor command (degrees if use_degrees)."""
        q = sim_to_real(q_sim, self._signs, self._offsets)  # apply sign/offset in sim space
        return np.degrees(q) if self._use_degrees else q

    def _obs_to_sim(self, q_cmd: np.ndarray) -> np.ndarray:
        q = np.radians(q_cmd) if self._use_degrees else q_cmd
        return real_to_sim(q, self._signs, self._offsets)

    # ----- lifecycle -----
    def start(self) -> None:
        if self._robot is None:
            self._robot = self._build_robot()
        if not getattr(self._robot, "is_connected", False):
            last_error = None
            connected = False
            for attempt in range(1, 6):
                try:
                    self._robot.connect(calibrate=False)
                    connected = True
                    break
                except RuntimeError as e:
                    last_error = e
                    if "motor check failed" not in str(e):
                        raise
                    if attempt == 5:
                        break
                    print(f"[lerobot] connect attempt {attempt} failed; retrying: {e}", flush=True)
                    time.sleep(1.0)
            if not connected:
                raise last_error
        self._sync_target_to_current_observation()

    def _sync_target_from_obs(self, obs: dict) -> None:
        """把控制目标同步到观测里的实际位置（上电/恢复时用）。"""
        arm_keys = [f"{name}.pos" for name in self._motor_names]
        if all(key in obs for key in arm_keys):
            arm_cmd = np.array([obs[key] for key in arm_keys], dtype=np.float64)
            self._target_sim = self._obs_to_sim(arm_cmd)
            self._last_arm_sim = self._target_sim.copy()
        grip_key = f"{self._gripper_name}.pos"
        if grip_key in obs:
            self._gripper_w = gripper_percent_to_width(
                obs[grip_key], self._grip_open_w, self._grip_open_pct, self._grip_closed_pct)

    def _sync_target_to_current_observation(self) -> None:
        if self._robot is None:
            return
        obs = self._read_observation_or_none("startup")
        if obs is None:
            return
        self._sync_target_from_obs(obs)

    def _build_robot(self):  # pragma: no cover - needs lerobot installed
        import importlib
        mod_path, cls_name = self._lerobot_class.rsplit(".", 1)
        cls = getattr(importlib.import_module(mod_path), cls_name)
        cfg_mod = importlib.import_module("lerobot.robots.so_follower.config_so_follower")
        kwargs = {"id": self._robot_id, "port": self._port, "use_degrees": self._use_degrees}
        if self._calibration_dir:
            kwargs["calibration_dir"] = Path(self._calibration_dir).expanduser()
        config = cfg_mod.SOFollowerRobotConfig(**kwargs)
        return cls(config)

    # ----- commands -----
    def set_arm_target(self, q_sim: np.ndarray) -> None:
        self._target_sim = np.asarray(q_sim, dtype=np.float64).reshape(-1)[: self._n]

    def set_gripper_width(self, width_m: float) -> None:
        self._gripper_w = float(width_m)

    def step(self) -> None:
        if self._robot is None or self._breached or self._consecutive_read_failures:
            # 读取失败期间（断电/丢串口）状态未知，不下发命令——
            # 否则恢复 tick 上会把断电前的旧目标先发出去（上电弹回）
            return
        cmd = self._sim_to_cmd(self._target_sim)
        action = {f"{name}.pos": float(cmd[i]) for i, name in enumerate(self._motor_names)}
        action[f"{self._gripper_name}.pos"] = gripper_width_to_percent(
            self._gripper_w, self._grip_open_w, self._grip_open_pct, self._grip_closed_pct)
        self._robot.send_action(action)

    def _read_observation_or_none(self, context: str) -> Optional[dict]:
        if self._robot is None:
            return {}
        last_error = None
        for attempt in range(1, self._read_state_retries + 1):
            try:
                obs = self._robot.get_observation()
                if self._consecutive_read_failures:
                    print(
                        f"[lerobot] {context} observation recovered after "
                        f"{self._consecutive_read_failures} failed cycle(s)",
                        flush=True,
                    )
                    if (self._breached or
                            self._consecutive_read_failures >= self._resync_after_failures):
                        # 断电/丢串口恢复：追"当前实际位置"而不是旧目标，
                        # 避免上电瞬间机械臂弹回断电前位姿（人手摆位会被拉走）
                        self._sync_target_from_obs(obs)
                        self._breached = False
                        print(
                            f"[lerobot] {context} target re-synced to current position",
                            flush=True,
                        )
                self._consecutive_read_failures = 0
                return obs
            except Exception as e:  # noqa: BLE001 - hardware SDK raises transport-specific errors
                last_error = e
                if attempt < self._read_state_retries and self._read_state_retry_delay_s:
                    time.sleep(self._read_state_retry_delay_s)
        self._consecutive_read_failures += 1
        if self._consecutive_read_failures >= self._max_cached_state_reads:
            self._breached = True
        print(
            f"[lerobot] {context} observation failed after {self._read_state_retries} "
            f"attempt(s); using cached state"
            f"{' and holding commands' if self._breached else ''}: {last_error}",
            flush=True,
        )
        return None

    def read_state(self) -> Tuple[np.ndarray, np.ndarray]:
        obs = self._read_observation_or_none("read_state")
        if obs is not None:
            arm_cmd = np.array([obs.get(f"{n}.pos", 0.0) for n in self._motor_names], dtype=np.float64)
            self._last_arm_sim = self._obs_to_sim(arm_cmd)
            # NOTE: 不得用观测覆盖 _gripper_w —— 命令宽度才是权威。每 tick 写回
            # 实测值会把开夹命令在舵机运动完成前拉回闭合值，夹爪永远打不开
            # （2026-09-08 根因：read_state 覆盖 set_gripper_width）。
            # 观测同步只发生在 start()/恢复重同步。
        grip_w = self._gripper_w
        qpos = build_state_vector(self._last_arm_sim, grip_w, self._arm_qpos_start,
                                  gripper_slots=self._gripper_slots)
        return qpos, np.zeros_like(qpos)

    def estop(self) -> None:
        if self._robot is None:
            return
        bus = getattr(self._robot, "bus", None)
        try:
            if bus is not None and hasattr(bus, "disable_torque"):
                bus.disable_torque()
            else:
                self._robot.disconnect()
        except Exception as e:  # noqa: BLE001
            print(f"[lerobot] estop error: {e}", flush=True)

    def close(self) -> None:
        if self._robot is not None:
            try:
                self._robot.disconnect()
            except Exception:
                pass

    @property
    def breached(self) -> bool:
        return self._breached
