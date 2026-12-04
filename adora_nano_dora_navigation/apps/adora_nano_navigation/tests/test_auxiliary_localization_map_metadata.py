#!/usr/bin/env python3
import json
import math
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[3]
MAP_PREFIX = ROOT / "mapping/maps/ms200_keyboard_map"
configs = [
    ROOT / "apps/adora_nano_navigation/localization_keyboard.yml",
    ROOT / "apps/adora_nano_navigation/localization_readonly.yml",
]

metadata = json.loads(
    MAP_PREFIX.with_suffix(".metadata.json").read_text(encoding="utf-8")
)
map_config = yaml.safe_load(
    MAP_PREFIX.with_suffix(".yaml").read_text(encoding="utf-8")
)

expected_width = int(metadata["width"])
expected_height = int(metadata["height"])
expected_resolution = float(map_config["resolution"])
expected_origin_x = float(map_config["origin"][0])
expected_origin_y = float(map_config["origin"][1])

assert math.isclose(
    float(metadata["resolution"]), expected_resolution, rel_tol=0.0, abs_tol=1e-12
), "map metadata and map YAML resolutions differ"

for path in configs:
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    nodes = {node["id"]: node for node in data["nodes"]}
    env = nodes["pose_monitor"]["env"]

    actual = {
        "width": int(env["MAP_WIDTH"]),
        "height": int(env["MAP_HEIGHT"]),
        "origin_x": float(env["ORIGIN_X"]),
        "origin_y": float(env["ORIGIN_Y"]),
        "resolution": float(env["RESOLUTION"]),
    }
    expected = {
        "width": expected_width,
        "height": expected_height,
        "origin_x": expected_origin_x,
        "origin_y": expected_origin_y,
        "resolution": expected_resolution,
    }
    for field, expected_value in expected.items():
        actual_value = actual[field]
        if isinstance(expected_value, float):
            matches = math.isclose(
                actual_value, expected_value, rel_tol=0.0, abs_tol=1e-12
            )
        else:
            matches = actual_value == expected_value
        if not matches:
            raise AssertionError(
                f"{path} {field}={actual_value!r}, current map requires "
                f"{expected_value!r}"
            )

print(
    "Auxiliary localization map metadata: PASS "
    f"({expected_width}x{expected_height}, origin=({expected_origin_x}, "
    f"{expected_origin_y}), resolution={expected_resolution})"
)
