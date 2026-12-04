"""Pure state machine for the valve-task closed loop (spec section 4)."""
from __future__ import annotations

from enum import Enum


class TaskState(str, Enum):
    IDLE = "IDLE"
    MOVING_TO_DETECT = "MOVING_TO_DETECT"
    CAPTURING = "CAPTURING"
    DETECTING = "DETECTING"
    COMPUTING_3D = "COMPUTING_3D"
    DECIDING = "DECIDING"
    APPROACHING = "APPROACHING"
    PRESSING = "PRESSING"
    RETURNING = "RETURNING"
    VERIFYING = "VERIFYING"
    DONE = "DONE"
    FAILED = "FAILED"


class StepOutcome(str, Enum):
    OK = "OK"
    FAILED = "FAILED"
    DETECTED_OPEN = "DETECTED_OPEN"
    DETECTED_NOT_OPEN = "DETECTED_NOT_OPEN"


_TRANSITIONS: dict[tuple[TaskState, StepOutcome], TaskState] = {
    (TaskState.IDLE, StepOutcome.OK): TaskState.MOVING_TO_DETECT,
    (TaskState.MOVING_TO_DETECT, StepOutcome.OK): TaskState.CAPTURING,
    (TaskState.CAPTURING, StepOutcome.OK): TaskState.DETECTING,
    (TaskState.DETECTING, StepOutcome.OK): TaskState.COMPUTING_3D,
    (TaskState.COMPUTING_3D, StepOutcome.OK): TaskState.DECIDING,
    (TaskState.DECIDING, StepOutcome.OK): TaskState.APPROACHING,
    (TaskState.APPROACHING, StepOutcome.OK): TaskState.PRESSING,
    (TaskState.PRESSING, StepOutcome.OK): TaskState.RETURNING,
    (TaskState.RETURNING, StepOutcome.OK): TaskState.VERIFYING,
    (TaskState.VERIFYING, StepOutcome.DETECTED_OPEN): TaskState.DONE,
}


class StateMachine:
    """Serial closed-loop state machine with bounded re-press attempts."""

    def __init__(self, max_attempts: int = 1):
        if max_attempts < 1:
            raise ValueError("max_attempts must be >= 1")
        self._max_attempts = max_attempts
        self._state = TaskState.IDLE
        self._attempt = 0

    @property
    def state(self) -> TaskState:
        return self._state

    @property
    def attempt(self) -> int:
        return self._attempt

    @property
    def attempts_left(self) -> int:
        return max(0, self._max_attempts - self._attempt)

    def _verify_outcome(self, outcome: StepOutcome) -> TaskState:
        if outcome == StepOutcome.DETECTED_OPEN:
            return TaskState.DONE
        self._attempt += 1
        if self._attempt >= self._max_attempts:
            return TaskState.FAILED
        # 重试回 COMPUTING_3D 而非 DECIDING：VERIFYING 已用新照片重新
        # 拍照+检测（_last_cap/_last_detection 已更新），按压后手柄位置
        # 可能已变，必须从新照片重算 3D 可操作点再决策/按压
        # （用户指出：重试时图片更新了、可操作点却还是旧的）
        return TaskState.COMPUTING_3D

    def advance(self, outcome: StepOutcome) -> TaskState:
        if self._state in (TaskState.DONE, TaskState.FAILED):
            return self._state  # terminal states absorb everything
        if outcome == StepOutcome.FAILED:
            self._state = TaskState.FAILED
            return self._state
        if self._state == TaskState.VERIFYING:
            self._state = self._verify_outcome(outcome)
            return self._state
        nxt = _TRANSITIONS.get((self._state, outcome))
        if nxt is None:
            self._state = TaskState.FAILED
            return self._state
        self._state = nxt
        return self._state

    def mark_done(self) -> TaskState:
        """External completion (decision says no press needed)."""
        if self._state in (TaskState.DONE, TaskState.FAILED):
            return self._state
        self._state = TaskState.DONE
        return self._state
