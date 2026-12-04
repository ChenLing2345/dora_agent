"""Replay the observed Kimi text reply through the real command validator."""
import copy
import json
from types import SimpleNamespace

import pytest

from adora_harness.physics.patrol import CommandInterpretationError, Patrol, TracedKimi
from adora_harness.physics.scene import WAYPOINTS
from adora_harness.physics.patrol_app import conversation_history


NAV = {"kind": "task", "reply": "前往螺丝刀抓取区域，完成后原地等待。",
       "program": [{"skill": "visit", "station": "driver"}]}


def native(command, name="patrol_command"):
    return {"tool_calls": [{"id": "call_1", "type": "function", "function": {
        "name": name, "arguments": json.dumps(command, ensure_ascii=False)}}]}


def planner(responses):
    requests, events = [], []
    responses = iter(responses)

    def post(url, json):
        requests.append(copy.deepcopy(json))
        message = next(responses)
        return SimpleNamespace(raise_for_status=lambda: None,
                               json=lambda: {"choices": [{"message": message}]})

    kimi = object.__new__(TracedKimi)
    kimi.client = SimpleNamespace(post=post)
    kimi.model = "test-model"
    kimi.emit = lambda kind, data: events.append((kind, data))
    return kimi, requests, events


def context():
    return {"instruction": "导航前往螺丝刀抓取区域", "registered": {}, "disabled": []}


@pytest.mark.parametrize("message", [native(NAV),
    {"content": json.dumps(NAV, ensure_ascii=False)},
    {"content": "```json\n" + json.dumps(NAV) + "\n```"}])
def test_navigation_understood_without_grasp_or_return(message):
    kimi, requests, events = planner([message])
    result = kimi.interpret(context())
    assert result == NAV
    assert len(requests) == 1
    assert requests[0]["tool_choice"] == "auto"  # Kimi thinking rejects pinned calls.
    assert events[-1][1]["motion_dispatched"] is False


def test_repair_preserves_original_instruction_and_invalid_response():
    bad = {"content": "已安排导航，请稍等。"}
    kimi, requests, events = planner([bad, native(NAV)])
    assert kimi.interpret(context()) == NAV
    feedback = json.loads(requests[1]["messages"][-1]["content"])
    assert feedback["instruction"] == context()["instruction"]
    assert feedback["previous_response"] == bad
    assert events[0][0] == "指令格式修复"


@pytest.mark.parametrize("bad", [
    {"content": json.dumps({**NAV, "program": [{"skill": "visit", "station": "made_up"}]})},
    {"content": json.dumps({**NAV, "finish": "home"})},
    {"content": "我将执行：" + json.dumps(NAV)},
    {"tool_calls": native(NAV)["tool_calls"] * 2},
    {**native(NAV, "unregistered_tool"), "content": json.dumps(NAV)},
    {"content": "[]"},
])
def test_text_and_native_calls_share_constraints(bad):
    kimi, requests, _ = planner([bad, native(NAV)])
    assert kimi.interpret(context()) == NAV
    assert len(requests) == 2


def test_failed_repair_is_bounded_and_explained():
    kimi, requests, events = planner([{"content": "好的"}] * 3)
    with pytest.raises(CommandInterpretationError, match="本条指令未启动动作"):
        kimi.interpret(context())
    assert len(requests) == 3
    assert events[-1][1]["retry"] is False
    assert all(e[1]["motion_dispatched"] is False for e in events)


def test_location_catalog_contains_actual_coordinates_and_names():
    patrol = object.__new__(Patrol)
    patrol.origin = [1., 2., .3]
    catalog = {x["station"]: x for x in patrol.locations()}
    assert "螺丝刀抓取区域" in catalog["driver"]["aliases"]
    assert catalog["driver"]["pose_xy_yaw"] == list(WAYPOINTS["point3"])
    assert catalog["home"]["pose_xy_yaw"] == patrol.origin


def test_reloading_completed_sessions_keeps_earlier_conversation(tmp_path):
    for name, previous in [("first", None), ("second", "first"), ("third", "second")]:
        path = tmp_path / name
        path.mkdir()
        rows = [{"kind": "对话", "data": {"role": "你", "text": name}}]
        if previous:
            rows.insert(0, {"kind": "续接已完成巡检", "data": {"session": previous}})
        (path / "session.jsonl").write_text("\n".join(json.dumps(r) for r in rows))
    assert [m["text"] for m in conversation_history(tmp_path / "third")] == ["first", "second", "third"]
