from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[3]
DATAFLOWS = (
    "adora_nano_mapping.yml",
    "localization_keyboard.yml",
    "localization_readonly.yml",
    "localization_verify.yml",
    "adora_nano_navigation.yml",
    "adora_nano_localization_navigation.yml",
    "adora_nano_persistent_navigation.yml",
    "adora_nano_slam_navigation.yml",
)


def test_production_dataflows_share_masked_full_circle_scan_contract():
    for filename in DATAFLOWS:
        path = ROOT / "apps/adora_nano_navigation" / filename
        dataflow = yaml.safe_load(path.read_text())
        nodes = {node["id"]: node for node in dataflow["nodes"]}
        lidar_env = nodes["ms200"]["env"]
        slam_env = nodes["karto_slam"]["env"]
        assert lidar_env["ANGLE_MIN_DEG"] == "0.0", filename
        assert lidar_env["ANGLE_MAX_DEG"] == "360.0", filename
        assert lidar_env["TARGET_POINT_COUNT"] == "450", filename
        assert lidar_env["MASK_ANGLE_RANGES_DEG"] == "106-262", filename
        assert slam_env["EXPECTED_LASER_BEAMS"] == "450", filename
