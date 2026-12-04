"""Press decision makers for the DECIDING state (spec section 8)."""
from __future__ import annotations

from dataclasses import dataclass

import requests


@dataclass(frozen=True)
class PressDecision:
    press: bool
    travel_m: float
    decision_type: str  # "rule" | "vlm"
    fallback: bool  # True when vlm failed and rule was used instead


class VlmDecisionError(Exception):
    """VLM decision endpoint failed (network / status / payload)."""


def rule_decide(state: str, press_travel_m: float) -> PressDecision:
    """Deterministic lookup table. Conservative: unknown state -> no press."""
    if state == "open":
        return PressDecision(False, 0.0, "rule", False)
    if state == "closed":
        return PressDecision(True, press_travel_m, "rule", False)
    if state == "half_open":
        return PressDecision(True, press_travel_m * 0.5, "rule", False)
    return PressDecision(False, 0.0, "rule", False)


def _press_flag(value) -> bool:
    """VLM 可能把布尔输出成字符串；只认明确为真的取值，其余一律不压（安全方向）。

    bool("false") == True 是误压事故根源：字符串必须走白名单，而不是 bool()。
    """
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        return value.strip().lower() in ("true", "1", "yes")
    return False


def vlm_decide(image_path: str, detections: dict, target_state: str,
               vlm_url: str, timeout_s: float = 60.0) -> PressDecision:
    """Ask the PC VLM /plan-press endpoint for a travel suggestion."""
    import json as _json

    try:
        with open(image_path, "rb") as fh:
            resp = requests.post(
                f"{vlm_url.rstrip('/')}/plan-press",
                files={"file": (image_path, fh, "image/jpeg")},
                data={
                    "detection_json": _json.dumps(detections),
                    "target_state": target_state,
                },
                timeout=timeout_s,
            )
        if resp.status_code != 200:
            raise VlmDecisionError(f"plan-press HTTP {resp.status_code}")
        payload = resp.json()
        press = _press_flag(payload.get("press", False))
        travel = float(payload.get("travel_m", 0.0))
        if travel < 0 or travel > 0.15:
            raise VlmDecisionError(f"travel_m out of range: {travel}")
        return PressDecision(press, travel, "vlm", False)
    except (requests.RequestException, ValueError, TypeError, AttributeError,
            OSError) as exc:
        raise VlmDecisionError(str(exc)) from exc


def decide(mode: str, state: str, press_travel_m: float, image_path: str,
           detections: dict, target_state: str,
           vlm_url: str) -> PressDecision:
    """DECIDING entry point. vlm failures silently fall back to rule."""
    if mode == "rule":
        return rule_decide(state, press_travel_m)
    if mode == "vlm":
        try:
            return vlm_decide(image_path, detections, target_state, vlm_url)
        except VlmDecisionError:
            rule = rule_decide(state, press_travel_m)
            return PressDecision(rule.press, rule.travel_m, "rule", True)
    raise ValueError(f"unknown decision mode: {mode}")
