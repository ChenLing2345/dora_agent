#!/usr/bin/env python3
from pathlib import Path

import yaml


APP = Path(__file__).resolve().parents[1]
MANIFEST = APP / "adora_nano_persistent_navigation.yml"
data = yaml.safe_load(MANIFEST.read_text(encoding="utf-8"))
nodes = {node["id"]: node for node in data["nodes"]}

bridge = nodes["cancel_command_control"]
assert bridge["path"] == (
    "../../planning/cancel_command_dora_node/build/cancel_command_dora_node"
)
assert bridge["inputs"] == {
    "tick": {"source": "dora/timer/millis/50"},
}
assert bridge["outputs"] == ["CancelCommand"]
assert bridge["env"] == {
    "CANCEL_COMMAND_FIFO": "/tmp/adora_cancel_command_fifo",
}

consumers = sorted(
    node_id
    for node_id, node in nodes.items()
    if node.get("inputs", {}).get("CancelCommand", {}).get("source")
    == "cancel_command_control/CancelCommand"
)
assert consumers == ["nav_supervisor", "pose_goal"]

# Cancellation is additive: the tested command and planning chain remains intact.
assert nodes["pose_goal"]["inputs"]["GoalCommand"]["source"] == (
    "goal_command_control/GoalCommand"
)
assert nodes["local_planner"]["inputs"]["path"]["source"] == (
    "path_planning_node/path"
)
assert nodes["nav_supervisor"]["inputs"]["CmdVelTwist"]["source"] == (
    "velocity_smoother/SmoothedCmdVelTwist"
)
assert nodes["chassis"]["inputs"]["CmdVelTwist"]["source"] == (
    "nav_supervisor/SafeCmdVelTwist"
)
assert nodes["navigation_status_bridge"]["inputs"] == {
    "NavigationStatus": {"source": "nav_supervisor/NavigationStatus"},
}

print("navigation cancel additive wiring: PASS")
