import json
import tempfile
import time
import unittest
from pathlib import Path

from adora_navigation_adapter import Adapter


class FakeRunner:
    def __init__(self):
        self.calls = []

    def __call__(self, args):
        self.calls.append(args)
        if args == ["status", "--json"]:
            return 0, json.dumps({"navigation": {"state": "REACHED"}}), ""
        return 0, "accepted", ""


def request(verb, params=None):
    return {
        "envelope_version": "1.0",
        "spec_version": "1.0.0",
        "request_id": "req-1",
        "verb": verb,
        "params": params or {},
    }


class AdapterTest(unittest.TestCase):
    def setUp(self):
        self.runner = FakeRunner()
        self.adapter = Adapter(self.runner)

    def test_named_waypoint_uses_existing_dora_bridge_client(self):
        result = self.adapter.handle(
            request("vendor.adora.nano.navigation.go_to_named", {"waypoint": "point1"})
        )
        self.assertTrue(result["ok"])
        self.assertEqual(result["code"], "QUEUED")
        self.assertEqual(result["request_id"], "req-1")
        self.assertEqual(self.runner.calls, [["point1"]])

    def test_status_is_read_only_and_returns_structured_snapshot(self):
        result = self.adapter.handle(request("vendor.adora.nano.navigation.get_status"))
        self.assertTrue(result["ok"])
        self.assertEqual(result["data"]["navigation"]["state"], "REACHED")
        self.assertEqual(self.runner.calls, [["status", "--json"]])

    def test_status_restores_fresh_pose_fields_from_supervisor_snapshot(self):
        with tempfile.TemporaryDirectory() as directory:
            status_file = Path(directory) / "navigation.json"
            status_file.write_text(json.dumps({
                "received_unix_ms": int(time.time() * 1000),
                "navigation": {"state": "REACHED", "goal_id": "",
                               "have_pose": True, "pose_age_ms": 20},
            }), encoding="utf-8")
            adapter = Adapter(self.runner, status_file=status_file)
            result = adapter.handle(request("vendor.adora.nano.navigation.get_status"))
            self.assertTrue(result["data"]["navigation"]["have_pose"])
            self.assertEqual(result["data"]["navigation"]["pose_age_ms"], 20)

            status_file.write_text(json.dumps({
                "received_unix_ms": int(time.time() * 1000) - 10000,
                "navigation": {"state": "REACHED", "goal_id": "",
                               "have_pose": True, "pose_age_ms": 20},
            }), encoding="utf-8")
            stale = adapter.handle(request("vendor.adora.nano.navigation.get_status"))
            self.assertNotIn("have_pose", stale["data"]["navigation"])

    def test_cancel_uses_existing_cancel_bridge(self):
        result = self.adapter.handle(request("vendor.adora.nano.navigation.cancel"))
        self.assertTrue(result["ok"])
        self.assertEqual(self.runner.calls, [["cancel"]])

    def test_raw_velocity_is_not_exposed(self):
        result = self.adapter.handle(request("vendor.adora.nano.navigation.cmd_vel"))
        self.assertFalse(result["ok"])
        self.assertEqual(result["code"], "UNSUPPORTED_VERB")
        self.assertEqual(self.runner.calls, [])


if __name__ == "__main__":
    unittest.main()
