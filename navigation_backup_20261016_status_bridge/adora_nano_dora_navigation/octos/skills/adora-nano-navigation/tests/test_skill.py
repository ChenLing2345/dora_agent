#!/usr/bin/env python3
import json
import os
import stat
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MAIN = ROOT / "main"


def write_fake_curl(directory: Path, statuses: list[str]) -> Path:
    fake = directory / "fake-curl"
    state_file = directory / "calls"
    fake.write_text(
        """#!/usr/bin/env python3
import json, os, sys
from pathlib import Path
args = ' '.join(sys.argv[1:])
state_file = Path(os.environ['FAKE_CALLS'])
if '/healthz' in args:
    print('{"status":"ok"}')
elif 'go_to_named' in args:
    print('{"ok":true,"code":"QUEUED","msg":"queued","data":{"waypoint":"point1"}}')
elif 'get_status' in args:
    calls = int(state_file.read_text() or '0') if state_file.exists() else 0
    states = json.loads(os.environ['FAKE_STATUSES'])
    state = states[min(calls, len(states) - 1)]
    goal_id = 'old-goal' if calls == 0 else 'point1-test'
    state_file.write_text(str(calls + 1))
    print(json.dumps({"ok": True, "code": "OK", "msg": "navigation status",
                      "data": {"navigation": {"state": state, "reason": state.lower(),
                      "goal_id": goal_id, "goal_distance": 0.0,
                      "have_pose": state != "POSE_TIMEOUT",
                      "pose_age_ms": 10 if state != "POSE_TIMEOUT" else -1,
                      "localization_lost_count": 0}}}))
elif 'navigation.cancel' in args:
    print('{"ok":true,"code":"CANCEL_REQUESTED","msg":"cancelled","data":{}}')
else:
    print('unexpected curl call', file=sys.stderr)
    sys.exit(22)
""",
        encoding="utf-8",
    )
    fake.chmod(fake.stat().st_mode | stat.S_IXUSR)
    state_file.write_text("0", encoding="utf-8")
    return fake


def run_main(statuses: list[str], payload: dict, tool: str = "navigate_to_waypoint"):
    with tempfile.TemporaryDirectory() as tmp:
        directory = Path(tmp)
        fake = write_fake_curl(directory, statuses)
        env = os.environ.copy()
        env.update(
            {
                "CURL_BIN": str(fake),
                "PYTHON_BIN": os.environ.get("PYTHON", "python3"),
                "FAKE_CALLS": str(directory / "calls"),
                "FAKE_STATUSES": json.dumps(statuses),
                "NAV_POLL_INTERVAL_S": "0",
                "NAV_TIMEOUT_S": "2",
            }
        )
        completed = subprocess.run(
            [str(MAIN), tool],
            input=json.dumps(payload),
            text=True,
            errors="replace",
            capture_output=True,
            env=env,
            timeout=5,
            check=False,
        )
        assert completed.returncode == 0, completed.stderr
        return json.loads(completed.stdout)


manifest = json.loads((ROOT / "manifest.json").read_text(encoding="utf-8"))
assert manifest["name"] == "adora-nano-navigation"
assert manifest["binary"] == "main"
assert [tool["name"] for tool in manifest["tools"]] == ["navigate_to_waypoint"]
schema = manifest["tools"][0]["input_schema"]
assert schema["required"] == ["waypoint"]
assert schema["properties"]["waypoint"]["enum"] == [
    "start", "point1", "point2", "point3", "point4"
]

success = run_main(["WAIT_GOAL", "EXECUTING", "REACHED"], {"waypoint": "point1"})
assert success["success"] is True, success
assert success["detail"]["state"] == "REACHED", success

blocked = run_main(["WAIT_GOAL", "BLOCKED"], {"waypoint": "point1"})
assert blocked["success"] is False, blocked
assert blocked["detail"]["state"] == "BLOCKED", blocked

invalid = run_main(["REACHED"], {"waypoint": "unknown"})
assert invalid["success"] is False, invalid
assert invalid["detail"]["state"] == "INVALID_PARAMS", invalid

unknown_tool = run_main(["REACHED"], {"waypoint": "point1"}, "wrong_tool")
assert unknown_tool["success"] is False, unknown_tool
assert unknown_tool["detail"]["state"] == "INVALID_TOOL", unknown_tool

not_localized = run_main(["POSE_TIMEOUT"], {"waypoint": "point1"})
assert not_localized["success"] is False, not_localized
assert not_localized["detail"]["state"] == "POSE_TIMEOUT", not_localized

still_running = run_main(["RUNNING"], {"waypoint": "point1"})
assert still_running["success"] is False, still_running
assert still_running["detail"]["state"] == "RUNNING", still_running

print("ADORA NANO synchronous Bash navigation skill: PASS")
