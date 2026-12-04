#!/usr/bin/env python3
from pathlib import Path

source = Path(__file__).resolve().parents[1] / "src" / "cancel_command_dora_node.cpp"
assert source.is_file(), f"missing cancel bridge source: {source}"
text = source.read_text(encoding="utf-8")
assert 'Send(context, "CancelCommand"' in text
assert text.count('Send(context, "') == 1
for forbidden in ("GoalCommand", "CmdVelTwist", "SafeCmdVelTwist", "ReplanRequest"):
    assert forbidden not in text, f"cancel bridge must not reference {forbidden}"
print("cancel bridge source boundary: PASS")
