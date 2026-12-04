#!/usr/bin/env python3
from pathlib import Path


ROOT = Path(__file__).resolve().parents[3]
source = (
    ROOT
    / "planning/rpp_local_controller_dora_node/src/rpp_local_controller_dora_node.cpp"
).read_text(encoding="utf-8")
cmake = (
    ROOT / "planning/rpp_local_controller_dora_node/CMakeLists.txt"
).read_text(encoding="utf-8")

assert "terminal_pose_controller" in source
assert "TerminalPoseController" in source
assert "terminal_clearance_latched" not in source
assert "min_body_clearance" not in source
assert "terminal_pose_controller.cpp" in cmake
assert "terminal_pose_controller_test" in cmake

print("Ubuntu RPP core with non-latching precision extension: PASS")
