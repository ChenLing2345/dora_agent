#!/usr/bin/env python3
from pathlib import Path

import yaml


APP = Path(__file__).resolve().parents[1]
MANIFEST = APP / "adora_nano_persistent_navigation.yml"
ROOT = APP.parents[1]
MAP_PREFIX = ROOT / "mapping/maps/ms200_keyboard_map"


def pgm_size(path):
    with path.open("rb") as stream:
        assert stream.readline().strip() == b"P5"
        line = stream.readline()
        while line.startswith(b"#"):
            line = stream.readline()
        return tuple(int(value) for value in line.split())

data = yaml.safe_load(MANIFEST.read_text(encoding="utf-8"))
assert data["_unstable_debug"]["enable_debug_inspection"] is True
nodes = {node["id"]: node for node in data["nodes"]}

required = {
    "ms200",
    "chassis",
    "karto_slam",
    "goal_command_control",
    "pose_goal",
    "path_planning_node",
    "local_planner",
    "velocity_smoother",
    "nav_supervisor",
    "navigation_run_recorder",
}
assert required <= nodes.keys()
initial_pose_env = nodes["initial_pose_control"]["env"]
assert "INITIAL_POSE_X" not in initial_pose_env
assert "INITIAL_POSE_Y" not in initial_pose_env
assert "INITIAL_POSE_YAW" not in initial_pose_env
assert (
    nodes["pose_goal"]["inputs"]["GoalCommand"]["source"]
    == "goal_command_control/GoalCommand"
)
pose_goal_env = nodes["pose_goal"]["env"]
assert str(pose_goal_env["DYNAMIC_GOAL_ONLY"]).lower() == "true"
assert "GOAL_X" not in pose_goal_env
assert "GOAL_Y" not in pose_goal_env
assert "GOAL_THETA" not in pose_goal_env
assert "GOAL_DISTANCE" not in pose_goal_env
assert "GOAL_LATERAL" not in pose_goal_env
assert (
    nodes["chassis"]["inputs"]["CmdVelTwist"]["source"]
    == "nav_supervisor/SafeCmdVelTwist"
)
for node_id in ("path_planning_node", "local_planner"):
    assert str(nodes[node_id]["env"]["FOOTPRINT_HALF_WIDTH"]) == "0.325"
    assert str(nodes[node_id]["env"]["FOOTPRINT_HALF_LENGTH"]) == "0.185"
assert nodes["karto_slam"]["env"]["SLAM_MODE"] == "localization"
assert nodes["karto_slam"]["env"]["POSE_LOG_PATH"] == "out/localization_quality.jsonl"
assert str(nodes["local_planner"]["env"]["GOAL_TOLERANCE"]) == "0.038"
assert str(nodes["nav_supervisor"]["env"]["GOAL_TOLERANCE"]) == "0.038"
assert nodes["navigation_run_recorder"]["inputs"]["NavigationStatus"]["source"] == "nav_supervisor/NavigationStatus"
assert nodes["navigation_run_recorder"]["inputs"]["CorrectedPose"]["source"] == "karto_slam/CorrectedPose"
assert nodes["navigation_run_recorder"]["inputs"]["LaserScan"]["source"] == "ms200/LaserScan"
assert nodes["navigation_run_recorder"]["inputs"]["Odometry"]["source"] == "chassis/Odometry"

map_config = yaml.safe_load(MAP_PREFIX.with_suffix(".yaml").read_text(encoding="utf-8"))
map_width, map_height = pgm_size(MAP_PREFIX.with_suffix(".pgm"))
expected_map = {
    "RESOLUTION": f"{float(map_config['resolution']):.9g}",
    "MAP_WIDTH": str(map_width),
    "MAP_HEIGHT": str(map_height),
    "ORIGIN_X": f"{float(map_config['origin'][0]):.9g}",
    "ORIGIN_Y": f"{float(map_config['origin'][1]):.9g}",
}
for key, expected in expected_map.items():
    assert str(pose_goal_env[key]) == expected
    if key != "MAP_WIDTH":
        assert str(nodes["local_planner"]["env"][key]) == expected

print("persistent navigation wiring: PASS")
