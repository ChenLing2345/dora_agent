import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch


MODULE_PATH = Path(__file__).resolve().parents[1] / "navigation_run_recorder.py"
SPEC = importlib.util.spec_from_file_location("navigation_run_recorder", MODULE_PATH)
recorder_module = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(recorder_module)


class RecorderTest(unittest.TestCase):
    def test_decodes_c_node_byte_payloads_and_python_string_payloads(self):
        class ArrowValue:
            def __init__(self, items):
                self.items = items

            def to_pylist(self):
                return self.items

        payload = b'{"state":"WAIT_GOAL","have_pose":true}'
        expected = {"state": "WAIT_GOAL", "have_pose": True}
        self.assertEqual(recorder_module.decode_dora_json(ArrowValue(list(payload))), expected)
        self.assertEqual(recorder_module.decode_dora_json(ArrowValue([payload.decode()])), expected)
        with self.assertRaises(ValueError):
            recorder_module.decode_dora_json(ArrowValue([]))

    def test_snapshot_and_goal_summary(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            pgm = root / "map.pgm"
            pgm.write_bytes(b"P5\n5 5\n255\n" + bytes([254] * 24 + [0]))
            map_yaml = root / "map.yaml"
            map_yaml.write_text("resolution: 0.05\norigin: [0, 0, 0]\n", encoding="utf-8")
            points = root / "waypoints.yaml"
            points.write_text(
                "waypoints:\n  point1:\n    x: 0.025\n    y: 0.025\n    yaw: 0.0\n",
                encoding="utf-8",
            )
            artifacts = {"map.pgm": pgm, "map.yaml": map_yaml, "waypoints.yaml": points}
            with patch.object(recorder_module, "ARTIFACTS", artifacts):
                recorder = recorder_module.RunRecorder(root / "runs")
                status = {
                    "goal_id": "goal-1", "have_goal": True, "state": "RUNNING",
                    "goal": {"x": 0.025, "y": 0.025, "theta": 0.0},
                    "goal_distance": 0.08, "replan_count": 0,
                    "local_mode": "BLOCKED", "local_reason": "terminal_collision",
                }
                recorder.record("NavigationStatus", status)
                recorder.record("CorrectedPose", {"predicted": False, "match_response": 0.12})
                recorder.record("NavigationStatus", {
                    **status, "state": "BLOCKED", "reason": "terminal_collision",
                    "goal_distance": 0.04, "replan_count": 3,
                    "nearest_live_obstacle_m": 0.39,
                    "nearest_collision_obstacle_m": 0.37,
                })
                recorder.close()
            report = json.loads((recorder.directory / "report.json").read_text(encoding="utf-8"))
            self.assertEqual(report["goals"][0]["terminal_state"], "BLOCKED")
            self.assertEqual(report["goals"][0]["min_goal_distance_m"], 0.04)
            self.assertEqual(report["goals"][0]["max_replan_count"], 3)
            self.assertEqual(report["goals"][0]["nearest_collision_obstacle_m"], 0.37)
            self.assertEqual(report["localization_match_response"]["count"], 1)
            self.assertTrue(report["map_point_clearance"]["point1"]["inside_0_4m_static_inflation"])
            self.assertEqual(report["map_point_clearance"]["point1"]["map_cell"], "free")
            self.assertFalse(report["map_point_clearance"]["point1"]["oriented_rectangle_clear"])
            self.assertEqual(len(report["artifacts"]["map.pgm"]["sha256"]), 64)

    def test_clearance_on_current_files_and_empty_waypoints(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            (root / "map.pgm").write_bytes(b"P5\n2 2\n255\n" + bytes([254, 0, 254, 254]))
            (root / "map.yaml").write_text("resolution: 0.05\norigin: [0, 0, 0]\n")
            waypoints = root / "waypoints.yaml"
            waypoints.write_text("waypoints: {}\n")
            self.assertEqual(recorder_module.waypoint_clearance_files(
                root / "map.yaml", root / "map.pgm", waypoints), {})
            waypoints.write_text(
                "waypoints:\n  point1:\n    x: 0.025\n    y: 0.075\n    yaw: 0.0\n")
            point = recorder_module.waypoint_clearance_files(
                root / "map.yaml", root / "map.pgm", waypoints)["point1"]
            self.assertEqual(point["map_cell"], "free")
            self.assertAlmostEqual(point["nearest_static_occupied_m"], 0.05)
            self.assertFalse(point["oriented_rectangle_clear"])


if __name__ == "__main__":
    unittest.main()
