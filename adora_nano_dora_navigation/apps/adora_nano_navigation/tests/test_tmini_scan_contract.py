from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[3]
FLOW = ROOT / "apps/adora_nano_navigation/tmini_raw_scan_test.yml"


def test_tmini_probe_flow_is_passive_and_contract_compatible():
    dataflow = yaml.safe_load(FLOW.read_text())
    nodes = {node["id"]: node for node in dataflow["nodes"]}
    assert set(nodes) == {"ms200", "scan_inspector"}

    lidar = nodes["ms200"]
    assert lidar["path"] == "../../driver/ydlidar_tmini_dora_node/build/ydlidar_tmini_dora_node"
    assert lidar["outputs"] == ["LaserScan"]
    assert lidar["env"]["OUTPUT_ID"] == "LaserScan"
    assert "CP2102" in lidar["env"]["SERIAL_PORT"]
    assert lidar["env"]["SERIAL_BAUD"] == "230400"

    inspector = nodes["scan_inspector"]
    assert inspector["inputs"]["LaserScan"]["source"] == "ms200/LaserScan"

    all_node_ids = {node_id.lower() for node_id in nodes}
    all_ports = {
        port.lower()
        for node in nodes.values()
        for port in [*node.get("inputs", {}), *node.get("outputs", [])]
    }
    assert not all_node_ids.intersection({"chassis", "planner", "controller", "keyboard_control"})
    assert not all_ports.intersection({"cmdvel", "cmdveltwist", "odometry"})
