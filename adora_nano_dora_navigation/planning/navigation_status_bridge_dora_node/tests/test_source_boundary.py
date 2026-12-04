#!/usr/bin/env python3
from pathlib import Path


SOURCE = Path(__file__).resolve().parents[1] / "src" / "navigation_status_bridge_dora_node.cpp"

assert SOURCE.is_file(), f"missing status bridge node source: {SOURCE}"
text = SOURCE.read_text(encoding="utf-8")

assert 'id != "NavigationStatus"' in text
assert "dora_send_output" not in text
for forbidden in (
    "GoalCommand",
    "CmdVelTwist",
    "SafeCmdVelTwist",
    "ReplanRequest",
    "SafetyStop",
):
    assert forbidden not in text, f"status bridge must not reference {forbidden}"

print("navigation status bridge source boundary: PASS")
