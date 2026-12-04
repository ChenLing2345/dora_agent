#!/usr/bin/env python3
from pathlib import Path

import yaml


APP = Path(__file__).resolve().parents[1]
MANIFEST = APP / "adora_nano_persistent_navigation.yml"
data = yaml.safe_load(MANIFEST.read_text(encoding="utf-8"))
nodes = {node["id"]: node for node in data["nodes"]}

bridge = nodes["navigation_status_bridge"]
assert bridge["path"] == (
    "../../planning/navigation_status_bridge_dora_node/build/"
    "navigation_status_bridge_dora_node"
)
assert bridge["inputs"] == {
    "NavigationStatus": {"source": "nav_supervisor/NavigationStatus"}
}
assert "outputs" not in bridge
assert bridge["env"] == {
    "NAVIGATION_STATUS_FILE": "/tmp/adora_navigation_status.json"
}

# Reassert the tested motion-control chain. The bridge must not replace or
# intercept any of these connections.
assert nodes["chassis"]["inputs"]["CmdVelTwist"]["source"] == (
    "nav_supervisor/SafeCmdVelTwist"
)
assert nodes["nav_supervisor"]["inputs"]["CmdVelTwist"]["source"] == (
    "velocity_smoother/SmoothedCmdVelTwist"
)
assert nodes["velocity_smoother"]["inputs"]["CmdVelTwist"]["source"] == (
    "local_planner/CmdVelTwist"
)
assert nodes["local_planner"]["inputs"]["path"]["source"] == (
    "path_planning_node/path"
)
assert nodes["pose_goal"]["inputs"]["GoalCommand"]["source"] == (
    "goal_command_control/GoalCommand"
)

print("navigation status leaf wiring: PASS")
