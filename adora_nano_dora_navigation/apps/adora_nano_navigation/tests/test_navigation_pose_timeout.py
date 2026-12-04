#!/usr/bin/env python3
from pathlib import Path

import yaml


app = Path(__file__).resolve().parents[1]
manifest = yaml.safe_load(
    (app / "adora_nano_persistent_navigation.yml").read_text(encoding="utf-8")
)
nodes = {node["id"]: node for node in manifest["nodes"]}

consumers = {
    "local_planner": nodes["local_planner"]["env"]["POSE_TIMEOUT_MS"],
    "nav_supervisor": nodes["nav_supervisor"]["env"]["POSE_TIMEOUT_MS"],
}
assert {name: str(value) for name, value in consumers.items()} == {
    "local_planner": "2000",
    "nav_supervisor": "2000",
}

print("navigation pose timeout wiring: PASS")
