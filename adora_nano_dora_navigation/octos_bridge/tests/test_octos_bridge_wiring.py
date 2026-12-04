from pathlib import Path
import unittest
import yaml


class OctosBridgeWiringTest(unittest.TestCase):
    def test_persistent_flow_connects_existing_spec_bridge_to_adapter_only(self):
        root = Path(__file__).resolve().parents[2]
        flow = yaml.safe_load(
            (root / "apps/adora_nano_navigation/adora_nano_persistent_navigation.yml")
            .read_text(encoding="utf-8")
        )
        nodes = {node["id"]: node for node in flow["nodes"]}
        adapter = nodes["adora_navigation_adapter"]
        bridge = nodes["octos_navigation_bridge"]
        assert adapter["inputs"] == {
            "cmd_request": {"source": "octos_navigation_bridge/cmd_request"},
            "tick": {"source": "dora/timer/millis/1000"},
        }
        assert set(adapter["outputs"]) == {"cmd_response", "capabilities"}
        assert bridge["inputs"] == {
            "cmd_response": {"source": "adora_navigation_adapter/cmd_response"},
            "capabilities": {"source": "adora_navigation_adapter/capabilities"},
        }
        assert bridge["outputs"] == ["cmd_request"]
        assert bridge["env"]["HTTP_PORT"] == "8769"

        serialized = yaml.safe_dump({"adapter": adapter, "bridge": bridge})
        for forbidden in ["CmdVelTwist", "SafeCmdVelTwist", "path_planning_node", "local_planner"]:
            assert forbidden not in serialized


if __name__ == "__main__":
    unittest.main()
