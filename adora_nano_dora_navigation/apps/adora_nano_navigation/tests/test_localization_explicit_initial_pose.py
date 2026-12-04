from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[3]


def test_keyboard_localization_requires_explicit_initial_pose():
    dataflow = yaml.safe_load(
        (ROOT / "apps/adora_nano_navigation/localization_keyboard.yml").read_text()
    )
    initial_pose = next(
        node for node in dataflow["nodes"] if node["id"] == "initial_pose_control"
    )
    env = initial_pose.get("env", {})
    assert "INITIAL_POSE_X" not in env
    assert "INITIAL_POSE_Y" not in env
    assert "INITIAL_POSE_YAW" not in env
