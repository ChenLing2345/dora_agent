"""Immutable mission requirements and independent observation contracts."""
from __future__ import annotations
import hashlib
import json
import math
import time
from dataclasses import dataclass, field, asdict
from typing import Any, Protocol
from jsonschema import Draft202012Validator


def canonical(value):
    return json.dumps(value, ensure_ascii=False, sort_keys=True, allow_nan=False)


def digest(value):
    return hashlib.sha256(canonical(value).encode()).hexdigest()


@dataclass(frozen=True)
class Tool:
    name: str
    description: str
    schema: dict
    resources: tuple[str, ...] = ("robot",)
    timeout_s: float = 120

    def validate(self, args):
        Draft202012Validator(self.schema).validate(args)
        canonical(args)


@dataclass(frozen=True)
class Step:
    id: str
    tool: str
    args: dict
    requires: tuple[str, ...] = ()
    evidence: tuple[str, ...] = ("controller",)
    max_attempts: int = 3
    # These are trusted deployment recovery names, never shell commands from a model.
    recoveries: tuple[str, ...] = ("reobserve",)


@dataclass(frozen=True)
class Mission:
    id: str
    goal: str
    robot_id: str
    steps: tuple[Step, ...]
    mode: str = "simulation"
    max_turns: int = 60
    deadline_s: float = 1800
    evidence_max_age_s: float = 5
    restore_evidence: tuple[str, ...] = ("joint_feedback",)

    @classmethod
    def load(cls, value):
        value = dict(value)
        value["steps"] = tuple(Step(**{**s, "requires": tuple(s.get("requires", ())),
                                      "evidence": tuple(s.get("evidence", ("controller",))),
                                      "recoveries": tuple(s.get("recoveries", ("reobserve",)))})
                               for s in value["steps"])
        value["restore_evidence"] = tuple(value.get("restore_evidence", ("joint_feedback",)))
        return cls(**value)

    def validate(self, tools):
        if self.mode not in ("simulation", "real") or not self.goal.strip() or not self.robot_id:
            raise ValueError("mission requires goal, robot_id and explicit mode")
        if not self.id or any(x not in "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-_" for x in self.id):
            raise ValueError("invalid mission id")
        if not self.steps or len({s.id for s in self.steps}) != len(self.steps):
            raise ValueError("mission steps must be nonempty and have unique ids")
        if not 1 <= self.max_turns <= 1000 or not 0 < self.deadline_s <= 86400:
            raise ValueError("invalid mission budget")
        if not 0 < self.evidence_max_age_s <= 30 or not self.restore_evidence:
            raise ValueError("fresh evidence and restore verification are mandatory")
        ids = {s.id for s in self.steps}
        for s in self.steps:
            if not s.id or any(x not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-_' for x in s.id):
                raise ValueError('invalid step id')
            if s.tool not in tools or not 1 <= s.max_attempts <= 5 or not s.evidence:
                raise ValueError(f"invalid tool/budget/evidence for {s.id}")
            if not set(s.requires) <= ids or s.id in s.requires:
                raise ValueError("invalid dependency")
            tools[s.tool].validate(s.args)
        visited = set()
        while len(visited) < len(ids):
            ready = {s.id for s in self.steps if set(s.requires) <= visited} - visited
            if not ready:
                raise ValueError("mission dependency cycle")
            visited |= ready

    def dump(self):
        return asdict(self)


@dataclass
class Observation:
    robot_id: str
    mode: str
    at: float
    motion_stopped: bool
    safe: bool
    holding: str = "unknown"
    facts: dict = field(default_factory=dict)
    reason: str = ""

    def __post_init__(self):
        if type(self.safe) is not bool or type(self.motion_stopped) is not bool:
            raise ValueError('sensor flags must be booleans')
        if not isinstance(self.at,(int,float)) or not math.isfinite(self.at):
            raise ValueError('invalid observation timestamp')
        if not isinstance(self.holding,str) or not isinstance(self.facts,dict):
            raise ValueError('invalid observation payload')


@dataclass
class Verdict:
    outcome: str  # passed, not_done, unknown, unsafe
    operation_id: str
    robot_id: str
    mode: str
    at: float
    evidence: list[dict] = field(default_factory=list)
    safe_to_retry: bool = False
    reason: str = ""

    def __post_init__(self):
        if type(self.safe_to_retry) is not bool or not isinstance(self.evidence,list):
            raise ValueError('invalid verification payload')

    def accepted(self, operation, mission, required):
        now = time.time()
        if self.outcome not in ("passed", "not_done", "unknown", "unsafe"):
            return False
        if self.operation_id != operation["id"] or self.robot_id != mission.robot_id or self.mode != mission.mode:
            return False
        stamps = [self.at] + [e.get("at", float("nan")) for e in self.evidence]
        if any(not isinstance(t, (int, float)) or not math.isfinite(t) or
               t < operation["created_at"] or not -1 <= now-t <= mission.evidence_max_age_s for t in stamps):
            return False
        if self.outcome == "passed":
            valid = {e.get("source") for e in self.evidence if e.get("artifact") and e.get("observed") is True}
            return set(required) <= valid
        return True


class Backend(Protocol):
    mode: str
    robot_id: str
    def observe(self) -> Observation: ...
    def execute(self, operation: dict, cancelled) -> dict: ...
    def verify(self, operation: dict) -> Verdict: ...
    def stop(self, reason: str) -> bool: ...


class Planner(Protocol):
    def choose(self, context: dict, allowed: list[str]) -> str: ...
